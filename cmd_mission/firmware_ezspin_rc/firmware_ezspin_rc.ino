#include <SimpleFOC.h>
#include <WiFi.h>
#include <ESPAsyncWebServer.h>
#include <ArduinoJson.h>
#include <Preferences.h>
#include <DNSServer.h>

// Set to 1 only if using Bluetooth Serial instead of WiFi.
// Keep 0 for WiFi RC (eliminates RF contention and saves 120KB RAM / 900KB Flash!).
#define ENABLE_BLUETOOTH 0
#if ENABLE_BLUETOOTH
#include "BluetoothSerial.h"
BluetoothSerial bluetooth;
#endif

#include "balancer_pinouts.h"
#include "imu.h"
#include "can.h"
#include "index_html.h"
#include "actor.h"

// ─────────────────────────────────────────────────────────────────────────────
// WIFI ACCESS POINT & WEBSOCKET CONFIGURATION
// ─────────────────────────────────────────────────────────────────────────────
// Open network by default (empty password = instant 1-tap connection from any phone)
// If you want a password, set AP_PASSWORD to at least 8 characters (e.g. "balancebot")
static const char* AP_SSID     = "BalanceBot";
static const char* AP_PASSWORD = "";

AsyncWebServer server(80);
AsyncWebSocket ws("/ws");
DNSServer      dnsServer;

// Thread-safe command sharing between Core 0 (WiFi) and Core 1 (Balancing loop)
static volatile float g_cmd_vel = 0.0f;
static volatile float g_cmd_yaw = 0.0f;
static portMUX_TYPE   g_cmd_mux = portMUX_INITIALIZER_UNLOCKED;

inline void setCommands(float vel, float yaw) {
  portENTER_CRITICAL(&g_cmd_mux);
  g_cmd_vel = vel;
  g_cmd_yaw = yaw;
  portEXIT_CRITICAL(&g_cmd_mux);
}

inline void getCommands(float& vel, float& yaw) {
  portENTER_CRITICAL(&g_cmd_mux);
  vel = g_cmd_vel;
  yaw = g_cmd_yaw;
  portEXIT_CRITICAL(&g_cmd_mux);
}

// ─────────────────────────────────────────────────────────────────────────────
// BALANCING & SIM-TO-REAL CONFIGURATION
// ─────────────────────────────────────────────────────────────────────────────
// Starts FALSE on power up: motors calibrate FOC sensors quietly at boot,
// but NO balancing voltage is sent until calibration succeeds or user enables it.
volatile bool balancing_enabled = false;

// 1. Sim Equilibrium Offset (CAD CoM sits at ~0.310 rad)
float sim_pitch_eq = 0.310f; // radians

// 2. Motor Polarity & Gyro Sign
float motor_sign   = 1.0f;   // Hardware verified forward polarity
float gyro_sign    = -1.0f;  // Converts MPU6050 pitch rate to MuJoCo convention

// 3. Power scaling & filtering
const float MAX_VOLTAGE    = 6.0f;   // Max voltage clamp (Volts)
float       torque_scale   = 0.60f;  // Hardware verified power scale
float       action_lpf     = 0.65f;  // Action filter removes jitter
const float MAX_FALL_ANGLE = 0.60f;  // ~34.4 degrees: emergency cutoff if robot tips
float       pitch_trim     = 0.0f;   // Real robot physical trim offset

// Telemetry state
float last_action_left  = 0.0f;
float last_action_right = 0.0f;
float last_pitch_rate   = 0.0f;
float current_cmd_vel   = 0.0f;
float current_cmd_yaw   = 0.0f;

// ─────────────────────────────────────────────────────────────────────────────
// MOTORS & ENCODERS
// ─────────────────────────────────────────────────────────────────────────────
MagneticSensorSPI encoder1 = MagneticSensorSPI(AS5147_SPI, 15);
MagneticSensorSPI encoder2 = MagneticSensorSPI(AS5147_SPI, 16);

BLDCMotor motor  = BLDCMotor(11);
BLDCMotor motor2 = BLDCMotor(11);
BLDCDriver3PWM driver1 = BLDCDriver3PWM(MOT1_A, MOT1_B, MOT1_C, MOT1_EN);
BLDCDriver3PWM driver2 = BLDCDriver3PWM(MOT2_A, MOT2_B, MOT2_C, MOT2_EN);

// CAN feedback
float       target_position  = 0.0f;
float       target_velocity  = 0.0f;
float       target_torque    = 0.0f;
MessageType current_mode     = CONTROL_TORQUE;
float       target_position2 = 0.0f;
float       target_velocity2 = 0.0f;
float       target_torque2   = 0.0f;
MessageType current_mode2    = CONTROL_TORQUE;

static unsigned long lastFeedbackUs = 0;
const  unsigned long FEEDBACK_US    = 10000;  // 100 Hz

// ── CAN & Balancing Control Callbacks ─────────────────────────────────────────
volatile float cmd_vel_linear  = 0.0f;
volatile float cmd_vel_angular = 0.0f;

// ── Zero-Drift Anti-Creep Regulator ───────────────────────────────────────────
float vel_gain_p    = 0.005f; // Velocity damping brake gain (adjust with 'B<val>')
float vel_gain_i    = 0.010f; // Position hold stiffness (adjust with 'V<val>')
float vel_integral  = 0.0f;   // Accumulated distance drift (rad of wheel angle)
float filtered_trim = 0.0f;   // Active holding pitch trim angle (rad)
float last_avg_vel  = 0.0f;   // Telemetry average velocity

// Calibration request flag across cores (Core 0 WiFi -> Core 1 IMU loop)
volatile bool g_cal_requested = false;

// Slew-rate ramped commanded velocity & yaw for buttery-smooth motion
static float ramped_cmd_vel = 0.0f;
static float ramped_cmd_yaw = 0.0f;

void stopMotors() {
  balancing_enabled = false;
  motor.target  = 0.0f;
  motor2.target = 0.0f;
  vel_integral  = 0.0f;
  filtered_trim = 0.0f;
  ramped_cmd_vel = 0.0f;
  ramped_cmd_yaw = 0.0f;
  setCommands(0.0f, 0.0f);
  Serial.println(F("[BAL] DISABLED — motors zeroed (Safe Standby)"));
#if ENABLE_BLUETOOTH
  bluetooth.println(F("[BAL] DISABLED — motors zeroed (Safe Standby)"));
#endif
  ws.textAll("{\"msg\":\"status\",\"balancing\":false}");
}

void enableBalancing() {
  motor.target  = 0.0f;
  motor2.target = 0.0f;
  vel_integral  = 0.0f;
  filtered_trim = 0.0f;
  ramped_cmd_vel = 0.0f;
  ramped_cmd_yaw = 0.0f;
  setCommands(0.0f, 0.0f);
  balancing_enabled = true;
  Serial.println(F("[BAL] ENABLED — RL balancing active!"));
#if ENABLE_BLUETOOTH
  bluetooth.println(F("[BAL] ENABLED — RL balancing active!"));
#endif
  ws.textAll("{\"msg\":\"status\",\"balancing\":true}");
}

// ─────────────────────────────────────────────────────────────────────────────
// WEBSOCKET EVENT HANDLER (Runs on Core 0)
// ─────────────────────────────────────────────────────────────────────────────
void onWsEvent(AsyncWebSocket* server,
               AsyncWebSocketClient* client,
               AwsEventType type,
               void* arg,
               uint8_t* data,
               size_t len)
{
  if (type == WS_EVT_CONNECT) {
    Serial.printf("[WS] Client #%u connected\n", client->id());
    // Send current balancing state & saved trim to new client
    char status_msg[128];
    snprintf(status_msg, sizeof(status_msg), 
             "{\"msg\":\"status\",\"balancing\":%s,\"trim_deg\":%.2f}", 
             balancing_enabled ? "true" : "false", 
             pitch_trim * 57.2958f);
    client->text(status_msg);
  } else if (type == WS_EVT_DISCONNECT) {
    Serial.printf("[WS] Client #%u disconnected — zeroing velocity\n", client->id());
    setCommands(0.0f, 0.0f);
  } else if (type == WS_EVT_DATA) {
    AwsFrameInfo* info = (AwsFrameInfo*)arg;
    if (info->final && info->index == 0 && info->len == len && info->opcode == WS_TEXT) {
      char buf[128];
      size_t copy_len = len < sizeof(buf) - 1 ? len : sizeof(buf) - 1;
      memcpy(buf, data, copy_len);
      buf[copy_len] = '\0';

      StaticJsonDocument<256> doc;
      if (deserializeJson(doc, buf) == DeserializationError::Ok) {
        if (doc.containsKey("cmd")) {
          const char* cmd = doc["cmd"];
          if (strcmp(cmd, "enable") == 0) {
            enableBalancing();
          } else if (strcmp(cmd, "disable") == 0) {
            stopMotors();
          } else if (strcmp(cmd, "calibrate") == 0) {
            g_cal_requested = true;
            Serial.println(F("[WS] Calibration requested by phone client!"));
          } else if (strcmp(cmd, "save_trim") == 0) {
            Preferences prefs;
            if (prefs.begin("balance", false)) {
              prefs.putFloat("trim", pitch_trim);
              prefs.end();
              Serial.printf("[WS] Saved trim %.4f rad (%.2f deg) to Flash!\n", pitch_trim, pitch_trim * 57.2958f);
              ws.textAll("{\"t\":\"notify\",\"msg\":\"Trim saved to Flash!\"}");
            }
          } else if (strcmp(cmd, "nudge_trim") == 0) {
            float delta_deg = doc["val"] | 0.0f;
            pitch_trim += delta_deg * 0.0174533f;
            vel_integral = 0.0f;
            filtered_trim = 0.0f;
            Serial.printf("[WS] Trim nudged by %.2f deg -> New trim: %.4f rad (%.2f deg)\n",
                          delta_deg, pitch_trim, pitch_trim * 57.2958f);
          } else if (strcmp(cmd, "set_pwr") == 0) {
            torque_scale = constrain(doc["val"] | torque_scale, 0.10f, 1.0f);
            Serial.printf("[WS] Power scale set to: %.2f\n", torque_scale);
          } else if (strcmp(cmd, "set_vi") == 0) {
            vel_gain_i = constrain(doc["val"] | vel_gain_i, 0.000f, 0.050f);
            Serial.printf("[WS] Position hold (vel_i) set to: %.4f\n", vel_gain_i);
          } else if (strcmp(cmd, "set_vp") == 0) {
            vel_gain_p = constrain(doc["val"] | vel_gain_p, 0.000f, 0.030f);
            Serial.printf("[WS] Damping brake (vel_p) set to: %.4f\n", vel_gain_p);
          } else if (strcmp(cmd, "set_lpf") == 0) {
            action_lpf = constrain(doc["val"] | action_lpf, 0.10f, 0.95f);
            Serial.printf("[WS] Action filter (LPF) set to: %.2f\n", action_lpf);
          }
        } else {
          float v = doc["vel"] | 0.0f;
          float y = doc["yaw"] | 0.0f;
          setCommands(constrain(v, -1.0f, 1.0f), constrain(y, -1.0f, 1.0f));
        }
      }
    }
  }
}

// Background FreeRTOS task on Core 0 for Web & DNS
void wifiTask(void* pvParameters) {
  for (;;) {
    dnsServer.processNextRequest();
    ws.cleanupClients();
    vTaskDelay(pdMS_TO_TICKS(10));
  }
}

// WiFi Event Handler for Live Diagnostics in Serial Monitor
void onWiFiEvent(WiFiEvent_t event, WiFiEventInfo_t info) {
  if (event == ARDUINO_EVENT_WIFI_AP_STACONNECTED) {
    Serial.printf("[WiFi] Client connected! MAC: %02X:%02X:%02X:%02X:%02X:%02X\n",
                  info.wifi_ap_staconnected.mac[0], info.wifi_ap_staconnected.mac[1],
                  info.wifi_ap_staconnected.mac[2], info.wifi_ap_staconnected.mac[3],
                  info.wifi_ap_staconnected.mac[4], info.wifi_ap_staconnected.mac[5]);
  } else if (event == ARDUINO_EVENT_WIFI_AP_STADISCONNECTED) {
    Serial.println(F("[WiFi] Client disconnected."));
  }
}

void initWiFi() {
  Serial.println(F("[WiFi] Starting WiFi Access Point..."));

  WiFi.onEvent(onWiFiEvent);
  WiFi.disconnect(true);
  delay(100);
  WiFi.mode(WIFI_AP);

  // Set maximum transmission power for strong signal
  WiFi.setTxPower(WIFI_POWER_19_5dBm);

  bool ap_ok = false;
  if (strlen(AP_PASSWORD) >= 8) {
    ap_ok = WiFi.softAP(AP_SSID, AP_PASSWORD, 1, 0, 4); // Channel 1, max 4 clients
    Serial.printf("[WiFi] AP Mode: Protected (password='%s')\n", AP_PASSWORD);
  } else {
    ap_ok = WiFi.softAP(AP_SSID); // Open network: instant connection, no password
    Serial.println(F("[WiFi] AP Mode: OPEN (no password required)"));
  }

  if (ap_ok) {
    Serial.printf("[WiFi] SUCCESS! Network '%s' is broadcasting.\n", AP_SSID);
    Serial.printf("[WiFi] Robot Web URL: http://%s\n", WiFi.softAPIP().toString().c_str());
  } else {
    Serial.println(F("[WiFi] CRITICAL ERROR: Failed to start softAP!"));
  }

  // Start Captive Portal DNS on port 53 (redirects any typed address to robot IP)
  dnsServer.start(53, "*", WiFi.softAPIP());

  // WebSocket
  ws.onEvent(onWsEvent);
  server.addHandler(&ws);

  // Web routes
  server.on("/", HTTP_GET, [](AsyncWebServerRequest* request) {
    request->send_P(200, "text/html", INDEX_HTML);
  });

  // Android & iOS Captive Portal detection handlers
  server.on("/generate_204", HTTP_GET, [](AsyncWebServerRequest* request) {
    request->send_P(200, "text/html", INDEX_HTML);
  });
  server.on("/hotspot-detect.html", HTTP_GET, [](AsyncWebServerRequest* request) {
    request->send_P(200, "text/html", INDEX_HTML);
  });

  // Progressive Web App Manifest
  server.on("/manifest.json", HTTP_GET, [](AsyncWebServerRequest* request) {
    const char manifest[] PROGMEM = "{"
      "\"name\":\"BalanceBot RC\","
      "\"short_name\":\"BalanceBot\","
      "\"start_url\":\"/\","
      "\"display\":\"standalone\","
      "\"background_color\":\"#0d0f17\","
      "\"theme_color\":\"#0d0f17\","
      "\"orientation\":\"portrait\","
      "\"icons\":[{"
        "\"src\":\"data:image/svg+xml,%3Csvg xmlns='http://www.w3.org/2000/svg' viewBox='0 0 100 100'%3E%3Ccircle cx='50' cy='50' r='45' fill='%230284c7'/%3E%3Cpath d='M30 65 L50 25 L70 65 Z' fill='%23ffffff'/%3E%3Ccircle cx='50' cy='65' r='10' fill='%23ef4444'/%3E%3C/svg%3E\","
        "\"sizes\":\"any\","
        "\"type\":\"image/svg+xml\","
        "\"purpose\":\"any maskable\""
      "}]"
    "}";
    request->send_P(200, "application/manifest+json", manifest);
  });

  server.onNotFound([](AsyncWebServerRequest* request) {
    request->send_P(200, "text/html", INDEX_HTML);
  });

  server.begin();
  Serial.println(F("[WiFi] Web Server & WebSocket active on port 80"));

  // Launch Core 0 background helper task for DNS & WS client cleanup
  xTaskCreatePinnedToCore(
    wifiTask,
    "wifiTask",
    4096,
    nullptr,
    1,
    nullptr,
    0   // Core 0
  );
}

// ─────────────────────────────────────────────────────────────────────────────
// PITCH ZERO CALIBRATION (100 Samples with Flash Persistence)
// ─────────────────────────────────────────────────────────────────────────────
void calibratePitchZero(Stream& port) {
  port.println(F("=================================================="));
  port.println(F("[CAL] Hold robot upright at natural balance point..."));
  port.println(F("[CAL] Sampling 100 IMU readings..."));

  motor.target  = 0.0f;
  motor2.target = 0.0f;
  motor.move();
  motor2.move();

  float sum_pitch = 0.0f;
  int count = 0;
  unsigned long timeout = millis() + 4000;

  while (count < 100 && millis() < timeout) {
    loopIMU();
    if (cache_valid) {
      cache_valid = false;
      sum_pitch += getPitchIMU();
      count++;
    }
    delay(5);
  }

  if (count >= 100) {
    pitch_trim = sum_pitch / 100.0f;
    Preferences prefs;
    if (prefs.begin("balance", false)) {
      prefs.putFloat("trim", pitch_trim);
      prefs.end();
      port.println(F("[CAL] Saved pitch zero offset to Flash memory!"));
    }
    vel_integral  = 0.0f;
    filtered_trim = 0.0f;
    port.printf("[CAL] SUCCESS! New pitch_trim = %.4f rad (%.2f deg)\n",
                pitch_trim, pitch_trim * 57.2958f);

    // Calibration completed successfully -> Automatically enable balancing!
    enableBalancing();
  } else {
    port.println(F("[CAL] Timeout, calibration incomplete! Balancing remains DISABLED."));
    stopMotors();
  }
  port.println(F("=================================================="));
}

// ─────────────────────────────────────────────────────────────────────────────
// SETUP (Runs on Core 1)
// ─────────────────────────────────────────────────────────────────────────────
void setup() {
  Serial.begin(250000);
  delay(500);
  Serial.println(F("\n=================================================="));
  Serial.println(F("         BALANCEBOT RC FIRMWARE STARTING          "));
  Serial.println(F("=================================================="));

  // 1. START WIFI IMMEDIATELY (So phone can see & connect right away!)
  initWiFi();

#if ENABLE_BLUETOOTH
  bluetooth.begin("FOCBalancerRC");
  Serial.println(F("[BT] BluetoothSerial initialized as 'FOCBalancerRC'"));
#endif

  // 2. Initialize IMU
  Serial.println(F("[INIT] Initializing MPU6050 IMU..."));
  if (!initIMU()) {
    Serial.println(F("[INIT] ERROR: IMU failed to initialize! Motor control halted."));
    Serial.println(F("[INIT] (WiFi remains active for diagnosis)"));
    while (true) {
      delay(100);
    }
  }
  delay(500);

  // 3. Initialize CAN
  initCAN();

  // 4. Initialize Encoders & Motors
  encoder1.init();
  encoder2.init();
  motor.linkSensor(&encoder1);
  motor2.linkSensor(&encoder2);

  driver1.voltage_power_supply = 12.0f;
  driver1.init();
  motor.linkDriver(&driver1);

  driver2.voltage_power_supply = 12.0f;
  driver2.init();
  motor2.linkDriver(&driver2);

  motor.controller  = MotionControlType::torque;
  motor2.controller = MotionControlType::torque;

  motor.voltage_limit  = MAX_VOLTAGE;
  motor2.voltage_limit = MAX_VOLTAGE;

  // SimpleFOC motor sensor & electrical alignment calibration
  motor.init();
  motor.initFOC();

  motor2.init();
  motor2.initFOC();

  // Load saved calibration from Flash
  Preferences prefs;
  if (prefs.begin("balance", true)) {
    pitch_trim = prefs.getFloat("trim", 0.0f);
    prefs.end();
    Serial.printf("[INIT] Loaded saved pitch zero offset: %.4f rad (%.2f deg)\n",
                  pitch_trim, pitch_trim * 57.2958f);
  }

  // Ensure motors stay off at boot until calibration completes or user enables
  stopMotors();

  Serial.println(F("=================================================="));
  Serial.println(F("[STATUS] BalanceBot Ready — SAFE STANDBY MODE"));
  Serial.println(F("[STATUS] 1. Connect phone to WiFi: 'BalanceBot'"));
  Serial.println(F("[STATUS] 2. Open browser: http://192.168.4.1"));
  Serial.println(F("[STATUS] 3. Hold robot upright & tap 'Calibrate & Start'"));
  Serial.println(F("=================================================="));
#if ENABLE_BLUETOOTH
  bluetooth.println(F("[STATUS] BalanceBot Powered Up — SAFE STANDBY MODE"));
  bluetooth.println(F("[STATUS] Send 'C' to calibrate & start, or 'E' to enable."));
#endif
}

void handleCommand(Stream& port) {
  String line = port.readStringUntil('\n');
  line.trim();
  if (line.length() > 0) {
    char c = toupper(line.charAt(0));
    float val = line.substring(1).toFloat();
    if (c == 'C') calibratePitchZero(port);
    else if (c == 'E') enableBalancing();
    else if (c == 'D') stopMotors();
    else if (c == 'V') {
      vel_gain_i = constrain(val, 0.0f, 1.0f);
      port.printf("[VEL_I] Position hold stiffness = %.4f (0=off)\n", vel_gain_i);
    }
    else if (c == 'B') {
      vel_gain_p = constrain(val, 0.0f, 0.2f);
      port.printf("[VEL_P] Velocity damping brake = %.4f\n", vel_gain_p);
    }
    else if (c == 'T') {
      pitch_trim = val;
      port.printf("[TRIM] Set pitch_trim = %.4f rad (%.2f deg)\n", pitch_trim, pitch_trim * 57.2958f);
    }
  }
}

// ─────────────────────────────────────────────────────────────────────────────
// MAIN BALANCING LOOP (Runs on Core 1)
// ─────────────────────────────────────────────────────────────────────────────
void loop() {
  // SimpleFOC high-speed loop
  motor.loopFOC();
  motor2.loopFOC();

  motor.move();
  motor2.move();

  receiveCANMessages();
  loopIMU();

  if (g_cal_requested) {
    g_cal_requested = false;
    calibratePitchZero(Serial);
    char res[128];
    snprintf(res, sizeof(res), 
             "{\"msg\":\"cal_done\",\"balancing\":%s,\"trim_rad\":%.4f,\"trim_deg\":%.2f}", 
             balancing_enabled ? "true" : "false",
             pitch_trim, pitch_trim * 57.2958f);
    ws.textAll(res);
  }

  if (cache_valid) {
    cache_valid = false;
    sendIMUData();

    if (!balancing_enabled) {
      motor.target  = 0.0f;
      motor2.target = 0.0f;
    } else {
      float current_pitch = getPitchIMU();
      float raw_pitch_rate = getPitchRateIMU() * gyro_sign;
      static float filtered_pitch_rate = 0.0f;
      filtered_pitch_rate = 0.75f * raw_pitch_rate + 0.25f * filtered_pitch_rate;
      last_pitch_rate = filtered_pitch_rate;

      float real_tilt = current_pitch - pitch_trim;

      // Emergency tip cutoff
      if (fabs(real_tilt) > MAX_FALL_ANGLE) {
        motor.target  = 0.0f;
        motor2.target = 0.0f;
        vel_integral  = 0.0f;
        filtered_trim = 0.0f;
        ramped_cmd_vel = 0.0f;
        ramped_cmd_yaw = 0.0f;
      } else {
        // Read commanded velocity & yaw from WebSocket (Core 0)
        float cmd_vel = 0.0f;
        float cmd_yaw = 0.0f;
        getCommands(cmd_vel, cmd_yaw);

        // If CAN bus sent a non-zero velocity command, apply it
        if (fabs(cmd_vel_linear) > 0.01f || fabs(cmd_vel_angular) > 0.01f) {
          cmd_vel = constrain(cmd_vel_linear, -1.0f, 1.0f);
          cmd_yaw = constrain(cmd_vel_angular, -1.0f, 1.0f);
        }

        // Slew Rate Limiter for Buttery Smooth Motion (100 Hz, dt = 0.01s)
        // Limits linear acceleration to ~1.8 units/s and yaw rate change to ~3.5 units/s
        const float MAX_ACCEL_STEP = 0.018f; // Smooth linear ramp
        const float MAX_YAW_STEP   = 0.035f; // Smooth steering ramp
        ramped_cmd_vel += constrain(cmd_vel - ramped_cmd_vel, -MAX_ACCEL_STEP, MAX_ACCEL_STEP);
        ramped_cmd_yaw += constrain(cmd_yaw - ramped_cmd_yaw, -MAX_YAW_STEP, MAX_YAW_STEP);

        current_cmd_vel = ramped_cmd_vel;
        current_cmd_yaw = ramped_cmd_yaw;

        // ── 1. Average Wheel Velocity & Zero-Drift Regulation ────────────────
        float avg_vel = 0.5f * (motor.shaft_velocity + motor2.shaft_velocity) * motor_sign;
        last_avg_vel = avg_vel;

        // Active zero-drift position hold only when commanded to stand still
        if (fabs(ramped_cmd_vel) < 0.05f) {
          // dt = 0.01s (100 Hz IMU rate). Anti-windup clamped to +/- 10.0 rad (~33 cm)
          vel_integral = constrain(vel_integral + avg_vel * 0.01f, -10.0f, 10.0f);
          float raw_trim = constrain((avg_vel * vel_gain_p) + (vel_integral * vel_gain_i), -0.08f, 0.08f);
          // Low-pass filter (0.50 new, 0.50 prev): smooth response without lag
          filtered_trim = 0.50f * raw_trim + 0.50f * filtered_trim;
        } else {
          // Actively driving: reset integral so it doesn't fight joystick commands
          vel_integral  = 0.0f;
          filtered_trim = 0.0f;
        }

        // ── 2. Construct 6-Observation Vector with Active Drift Trim ──────────
        // [0] pitch: real_tilt + sim_pitch_eq + filtered_trim
        // [1] pitch_rate (rad/s)
        // [2] left wheel angular velocity * 0.1f
        // [3] right wheel angular velocity * 0.1f
        // [4] commanded velocity in [-1.0, 1.0] (smoothly ramped)
        // [5] commanded yaw rate in [-1.0, 1.0] (smoothly ramped)
        float obs[6];
        obs[0] = real_tilt + sim_pitch_eq + filtered_trim;
        obs[1] = filtered_pitch_rate;
        obs[2] = motor.shaft_velocity * motor_sign * 0.1f;
        obs[3] = motor2.shaft_velocity * motor_sign * 0.1f;
        obs[4] = ramped_cmd_vel;
        obs[5] = ramped_cmd_yaw;

        // Run neural network inference
        float raw_action[2] = {0.0f, 0.0f};
        actor_forward(obs, raw_action);

        // Low pass filter actions to remove motor jitter
        static float filtered_action[2] = {0.0f, 0.0f};
        filtered_action[0] = action_lpf * raw_action[0] + (1.0f - action_lpf) * filtered_action[0];
        filtered_action[1] = action_lpf * raw_action[1] + (1.0f - action_lpf) * filtered_action[1];

        last_action_left  = filtered_action[0];
        last_action_right = filtered_action[1];

        // Apply voltages
        motor.target  = constrain(filtered_action[0] * motor_sign * MAX_VOLTAGE * torque_scale, -MAX_VOLTAGE, MAX_VOLTAGE);
        motor2.target = constrain(filtered_action[1] * motor_sign * MAX_VOLTAGE * torque_scale, -MAX_VOLTAGE, MAX_VOLTAGE);
      }
    }
  }

  // CAN Feedback at 100 Hz
  unsigned long now = micros();
  if (now - lastFeedbackUs >= FEEDBACK_US) {
    lastFeedbackUs = now;
    sendFeedback();
    sendFeedback2();
  }

  // WebSocket Live Telemetry at 10 Hz (Only when browser client is connected)
  static unsigned long lastWsTelemUs = 0;
  if (now - lastWsTelemUs >= 100000) { // 100ms = 10 Hz
    lastWsTelemUs = now;
    if (ws.count() > 0) {
      char tbuf[256];
      float current_pitch = getPitchIMU();
      float tilt_deg = (current_pitch - pitch_trim) * 57.2958f;
      float rate_deg = last_pitch_rate * 57.2958f;
      float wl = motor.shaft_velocity * motor_sign;
      float wr = motor2.shaft_velocity * motor_sign;
      snprintf(tbuf, sizeof(tbuf),
        "{\"t\":\"telem\",\"bal\":%s,\"tilt\":%.2f,\"rate\":%.1f,\"wl\":%.1f,\"wr\":%.1f,\"trim\":%.2f,\"pwr\":%.2f,\"vi\":%.3f,\"vp\":%.3f,\"lpf\":%.2f}",
        balancing_enabled ? "true" : "false",
        tilt_deg,
        rate_deg,
        wl,
        wr,
        pitch_trim * 57.2958f,
        torque_scale,
        vel_gain_i,
        vel_gain_p,
        action_lpf
      );
      ws.textAll(tbuf);
    }
  }

  // Tuning & control commands via Serial or Bluetooth
  if (Serial.available()) {
    handleCommand(Serial);
  }
#if ENABLE_BLUETOOTH
  if (bluetooth.available()) {
    handleCommand(bluetooth);
  }
#endif
}

