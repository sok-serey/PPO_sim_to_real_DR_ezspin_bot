#ifndef RL_CONFIG_H
#define RL_CONFIG_H

// ─────────────────────────────────────────────────────────────────────────────
// Mapping between the EzSpin hardware and the simulator's conventions.
// Simulator: positive pitch = top leans forward, positive action = wheel
// pushes the robot forward, slot 0 = wheel on the -y side (the RIGHT wheel
// when facing forward), positive yaw = turning left.
//
// "Forward" here = the way positive motor voltage drives the robot, as in the
// EzSpin PID. The defaults follow from that PID; check each one with the 'L'
// log before enabling (deploy/README.md, "Calibration").
// ─────────────────────────────────────────────────────────────────────────────

// Applied to both motor targets and both shaft velocities.
#define FORWARD_SIGN      1.0f

// Which EzSpin motor is the policy's slot 0 (right wheel, sim -y side): 1 or 2.
#define SLOT0_MOTOR       1

// The PID drives positive voltage when getPitchIMU() goes negative, so leaning
// forward makes getPitchIMU() decrease: flip it.
#define PITCH_SIGN       -1.0f

// imu.cpp's getRollIMU() is the same axis as its pitch, so the sideways tilt
// is taken from ypr[1] instead. Positive = top leans to the right.
#define ROLL_SIGN         1.0f

// Raw MPU6050 gyro axes (0 = x, 1 = y, 2 = z) and signs for each rate.
#define GYRO_PITCH_AXIS   0
#define GYRO_PITCH_SIGN   1.0f
#define GYRO_ROLL_AXIS    1
#define GYRO_ROLL_SIGN    1.0f
#define GYRO_YAW_AXIS     2
#define GYRO_YAW_SIGN     1.0f
#define GYRO_LSB_PER_DPS  16.4f   // MPU6050_GYRO_FS_2000, set in imu.cpp

// ─────────────────────────────────────────────────────────────────────────────
// Actuation and safety
// ─────────────────────────────────────────────────────────────────────────────
// Policy action 1.0 -> this many volts (the PID's limit is also 6 V).
// The sim models action 1.0 as 0.3 N·m of wheel torque. Tunable: AV<volts>.
#define VOLTS_PER_ACTION  6.0f

#define FALL_ANGLE        0.6f    // rad from balance, same as the sim termination
#define ARM_ANGLE         0.15f   // must be held this close to balance to enable

#endif
