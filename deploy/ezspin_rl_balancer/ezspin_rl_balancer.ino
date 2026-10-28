// ─────────────────────────────────────────────────────────────────────────────
// EzSpin RL balancer: runs the PPO policy trained in balance_bot_rl on the
// EzSpin ESP32 board, in place of the cascaded PID in ezspin_robot_balancing.
//
// imu.*, can.*, balancer_pinouts.h and src/ are copied unchanged from the
// EzSpin repo by deploy/sync_ezspin.sh. Read deploy/README.md before powering.
// ─────────────────────────────────────────────────────────────────────────────
#include <SimpleFOC.h>
#include "balancer_pinouts.h"
#include "imu.h"
#include "can.h"
#include "BluetoothSerial.h"
#include "./src/MPU6050/MPU6050_6Axis_MotionApps612.h"
#include "rl_config.h"
#include "policy.h"

BluetoothSerial bluetooth;

// ── From imu.cpp ──────────────────────────────────────────────────────────────
extern MPU6050 mpu;
extern float   ypr[3];

// ─────────────────────────────────────────────────────────────────────────────
// State shared with can.cpp (same names as the original firmware)
// CAN ID 0x010: data[0] = 0x01 enable, 0x00 disable
// CAN ID 0x020: linear.x, angular.z (only linear.x is used, and only if the
//               policy was trained with --command-vel)
// ─────────────────────────────────────────────────────────────────────────────
volatile bool  balancing_enabled = false;   // starts DISABLED, unlike the PID firmware
volatile float cmd_vel_linear    = 0.0f;
volatile float cmd_vel_angular   = 0.0f;

MagneticSensorSPI encoder1 = MagneticSensorSPI(AS5147_SPI, 15);
MagneticSensorSPI encoder2 = MagneticSensorSPI(AS5147_SPI, 16);

BLDCMotor motor  = BLDCMotor(11);
BLDCMotor motor2 = BLDCMotor(11);
BLDCDriver3PWM driver1 = BLDCDriver3PWM(MOT1_A, MOT1_B, MOT1_C, MOT1_EN);
BLDCDriver3PWM driver2 = BLDCDriver3PWM(MOT2_A, MOT2_B, MOT2_C, MOT2_EN);

float       target_position  = 0.0f;
float       target_velocity  = 0.0f;
float       target_torque    = 0.0f;
MessageType current_mode     = CONTROL_TORQUE;

float       target_position2 = 0.0f;
float       target_velocity2 = 0.0f;
float       target_torque2   = 0.0f;
MessageType current_mode2    = CONTROL_TORQUE;

// ─────────────────────────────────────────────────────────────────────────────
// RL controller state
// ─────────────────────────────────────────────────────────────────────────────
float obs[POLICY_OBS_DIM];
float action[POLICY_ACT_DIM];
float prev_action[POLICY_ACT_DIM] = {0.0f, 0.0f};

float volts_per_action = VOLTS_PER_ACTION;
float balance_pitch    = 0.0f;   // real robot's balance pitch (PITCH_SIGN * getPitchIMU()), set with Z or BP
bool  dry_run          = false;  // run the policy, print, but keep motors at 0 V
bool  logging          = false;

float         jog_volts[2]  = {0.0f, 0.0f};  // per policy slot
unsigned long jog_until_ms  = 0;

static unsigned long lastControlUs  = 0;
static unsigned long lastFeedbackUs = 0;
const  unsigned long FEEDBACK_US    = 10000;  // 100 Hz
static uint32_t      step_count     = 0;
static uint32_t      overrun_count  = 0;

// ── Policy slot (0 = right wheel / sim -y, 1 = left) → EzSpin motor ─────────
BLDCMotor& slotMotor(int slot) {
  return ((slot == 0) == (SLOT0_MOTOR == 1)) ? motor : motor2;
}

void setSlotVolts(int slot, float volts) {
  slotMotor(slot).target = constrain(FORWARD_SIGN * volts, -VOLTAGE_LIMIT, VOLTAGE_LIMIT);
}

void broadcast(const char* msg) {
  Serial.println(msg);
  bluetooth.println(msg);
}

// ─────────────────────────────────────────────────────────────────────────────
// Observation, in the exact order and units of BalanceBotEnv._get_obs():
//   pitch, roll, pitch_rate, roll_rate, yaw_rate,
//   0.1 * wheel_vel slot0, 0.1 * wheel_vel slot1, cmd_vel, prev_action[2]
// The policy was trained balancing at POLICY_PITCH_EQ, so the real balance
// pitch is shifted onto it.
// ─────────────────────────────────────────────────────────────────────────────
void readObservation() {
  int16_t g[3];
  mpu.getRotation(&g[0], &g[1], &g[2]);
  const float k = DEG_TO_RAD / GYRO_LSB_PER_DPS;

  obs[0] = PITCH_SIGN * getPitchIMU() - balance_pitch + POLICY_PITCH_EQ;
  obs[1] = ROLL_SIGN * ypr[1];
  obs[2] = GYRO_PITCH_SIGN * g[GYRO_PITCH_AXIS] * k;
  obs[3] = GYRO_ROLL_SIGN  * g[GYRO_ROLL_AXIS]  * k;
  obs[4] = GYRO_YAW_SIGN   * g[GYRO_YAW_AXIS]   * k;
  obs[5] = FORWARD_SIGN * slotMotor(0).shaft_velocity * 0.1f;
  obs[6] = FORWARD_SIGN * slotMotor(1).shaft_velocity * 0.1f;
  obs[7] = POLICY_USES_CMD_VEL ? (float)cmd_vel_linear : 0.0f;
  obs[8] = prev_action[0];
  obs[9] = prev_action[1];
}

float pitchError() { return obs[0] - POLICY_PITCH_EQ; }

// ─────────────────────────────────────────────────────────────────────────────
// STOP / ENABLE — called from serial commands and can.cpp
// ─────────────────────────────────────────────────────────────────────────────
void stopMotors() {
  motor.target  = 0.0f;
  motor2.target = 0.0f;
  prev_action[0] = prev_action[1] = 0.0f;
  broadcast("[RL] DISABLED — motors zeroed");
}

void enableBalancing() {
  readObservation();
  if (fabsf(pitchError()) > ARM_ANGLE) {
    char buf[96];
    snprintf(buf, sizeof(buf), "[RL] not enabled: pitch error %.3f rad, hold within %.2f of balance",
             pitchError(), ARM_ANGLE);
    broadcast(buf);
    return;
  }
  prev_action[0] = prev_action[1] = 0.0f;
  jog_until_ms = 0;
  dry_run = false;
  balancing_enabled = true;
  broadcast("[RL] ENABLED — policy driving motors");
}

void disableBalancing(const char* why) {
  balancing_enabled = false;
  stopMotors();
  if (why) broadcast(why);
}

// ─────────────────────────────────────────────────────────────────────────────
// CONTROL STEP — 100 Hz, matching the simulator's control rate
// ─────────────────────────────────────────────────────────────────────────────
void controlStep() {
  readObservation();
  bool run_policy = balancing_enabled || dry_run;

  if (run_policy) {
    policyForward(obs, action);
    for (int i = 0; i < POLICY_ACT_DIM; i++) {
      action[i] = constrain(action[i], -1.0f, 1.0f);
      prev_action[i] = action[i];
    }
  } else {
    action[0] = action[1] = 0.0f;
  }

  if (balancing_enabled) {
    // Same termination as the sim: beyond this the policy has never been trained.
    if (fabsf(pitchError()) > FALL_ANGLE || fabsf(obs[1]) > FALL_ANGLE) {
      disableBalancing("[RL] FELL — pitch/roll past FALL_ANGLE");
      return;
    }
    setSlotVolts(0, action[0] * volts_per_action);
    setSlotVolts(1, action[1] * volts_per_action);
  } else if (millis() < jog_until_ms) {
    setSlotVolts(0, jog_volts[0]);
    setSlotVolts(1, jog_volts[1]);
  } else {
    motor.target  = 0.0f;
    motor2.target = 0.0f;
  }

  // CSV at 20 Hz: t_ms, 10 obs, 2 actions, enabled
  if (logging && step_count % 5 == 0) {
    Serial.printf("%lu", millis());
    for (int i = 0; i < POLICY_OBS_DIM; i++) Serial.printf(",%.4f", obs[i]);
    Serial.printf(",%.4f,%.4f,%d\n", action[0], action[1], (int)balancing_enabled);
  }
  step_count++;
}

// ─────────────────────────────────────────────────────────────────────────────
// COMMANDS  (Serial Monitor @ 250000 or Bluetooth "FOCBalancer")
//   E        → enable (only if held within ARM_ANGLE of balance)
//   D        → disable, motors 0 V
//   T        → toggle dry run: policy runs and logs, motors stay at 0 V
//   L        → toggle CSV log (t_ms, 10 obs, 2 actions, enabled)
//   Z        → current pitch becomes the balance pitch (hold robot at its balance point)
//   BP0.02   → set balance pitch (rad)
//   AV6      → volts per unit action
//   J1.0     → jog both wheels at +1.0 V for 0.5 s (should drive FORWARD)
//   K1.0     → jog slot0 +1.0 V, slot1 -1.0 V for 0.5 s (should turn LEFT)
//   ?        → status
// ─────────────────────────────────────────────────────────────────────────────
void printStatus(Stream& port) {
  port.printf("enabled=%d dry_run=%d log=%d  volts_per_action=%.2f  balance_pitch=%.4f\n",
              (int)balancing_enabled, (int)dry_run, (int)logging, volts_per_action, balance_pitch);
  port.printf("policy pitch_eq=%.4f uses_cmd_vel=%d  pitch_err=%.4f roll=%.4f  overruns=%lu\n",
              POLICY_PITCH_EQ, POLICY_USES_CMD_VEL, pitchError(), obs[1], overrun_count);
  port.printf("obs:");
  for (int i = 0; i < POLICY_OBS_DIM; i++) port.printf(" %.3f", obs[i]);
  port.printf("\n");
}

void startJog(float v0, float v1, Stream& port) {
  if (balancing_enabled) { port.println(F("[RL] disable first (D)")); return; }
  jog_volts[0] = constrain(v0, -VOLTAGE_LIMIT, VOLTAGE_LIMIT);
  jog_volts[1] = constrain(v1, -VOLTAGE_LIMIT, VOLTAGE_LIMIT);
  jog_until_ms = millis() + 500;
}

void handleCommands(Stream& port) {
  if (!port.available()) return;
  String line = port.readStringUntil('\n');
  line.trim();
  if (line.length() == 0) return;

  char  c   = toupper(line[0]);
  float val = line.substring(1).toFloat();

  if (line.equalsIgnoreCase("E"))      enableBalancing();
  else if (line.equalsIgnoreCase("D")) disableBalancing(nullptr);
  else if (line.equalsIgnoreCase("T")) {
    if (balancing_enabled) { port.println(F("[RL] disable first (D)")); return; }
    dry_run = !dry_run;
    port.printf("[RL] dry run %s\n", dry_run ? "ON (motors stay at 0 V)" : "OFF");
  }
  else if (line.equalsIgnoreCase("L")) {
    logging = !logging;
    if (logging) Serial.println(F("t_ms,pitch,roll,pitch_rate,roll_rate,yaw_rate,wheel0,wheel1,cmd_vel,prev0,prev1,act0,act1,enabled"));
  }
  else if (line.equalsIgnoreCase("Z")) {
    balance_pitch = PITCH_SIGN * getPitchIMU();
    port.printf("[RL] balance_pitch = %.4f rad\n", balance_pitch);
  }
  else if (line[0] == '?') printStatus(port);
  else if (line.length() > 2 && c == 'B' && toupper(line[1]) == 'P') balance_pitch = line.substring(2).toFloat();
  else if (line.length() > 2 && c == 'A' && toupper(line[1]) == 'V') volts_per_action = constrain(line.substring(2).toFloat(), 0.0f, VOLTAGE_LIMIT);
  else if (c == 'J') startJog(val, val, port);
  else if (c == 'K') startJog(val, -val, port);
  else { port.println(F("unknown command, send ? for status")); return; }

  if (c == 'B' || c == 'A') printStatus(port);
}

// ─────────────────────────────────────────────────────────────────────────────
// SETUP — same hardware init as the original EzSpin firmware
// ─────────────────────────────────────────────────────────────────────────────
void setup() {
  Serial.begin(250000);
  bluetooth.begin("FOCBalancer");
  _delay(1000);

  float err = policySelfTest();
  Serial.printf("[RL] policy self-test max error %.2e %s\n", err, err < 1e-3f ? "OK" : "MISMATCH — re-export!");
  if (err >= 1e-3f) while (true);

  if (!initIMU()) {
    Serial.println(F("IMU error - halting!"));
    while (true);
  }
  _delay(1000);

  initCAN();

  encoder1.init();
  encoder2.init();
  motor.linkSensor(&encoder1);
  motor2.linkSensor(&encoder2);

  driver1.voltage_power_supply = 8;
  driver1.init();
  motor.linkDriver(&driver1);

  driver2.voltage_power_supply = 8;
  driver2.init();
  motor2.linkDriver(&driver2);

  motor.controller  = MotionControlType::torque;
  motor2.controller = MotionControlType::torque;

  motor.useMonitoring(Serial);
  motor2.useMonitoring(Serial);

  motor.init();
  motor2.init();
  motor.initFOC();
  motor2.initFOC();

  motor.target  = 0.0f;
  motor2.target = 0.0f;

  Serial.println(F("Ready — DISABLED. Commands: E D T L Z BP AV J K ?"));
  bluetooth.println(F("Ready — DISABLED. Commands: E D T L Z BP AV J K ?"));
}

// ─────────────────────────────────────────────────────────────────────────────
// MAIN LOOP
// ─────────────────────────────────────────────────────────────────────────────
void loop() {
  // ── FOC — must run as fast as possible ───────────────────────────────────
  motor.loopFOC();
  motor2.loopFOC();

  motor.move();
  motor2.move();

  receiveCANMessages();

  loopIMU();
  if (cache_valid) {
    cache_valid = false;
    sendIMUData();
  }

  // ── Policy at a fixed 100 Hz ─────────────────────────────────────────────
  unsigned long now = micros();
  if (now - lastControlUs >= CONTROL_PERIOD_US) {
    if (lastControlUs != 0 && now - lastControlUs > 2 * CONTROL_PERIOD_US) overrun_count++;
    lastControlUs = now;
    controlStep();
  }

  if (now - lastFeedbackUs >= FEEDBACK_US) {
    lastFeedbackUs = now;
    sendFeedback();
    sendFeedback2();
  }

  handleCommands(Serial);
  handleCommands(bluetooth);
}
