# Deploy to the EzSpin robot

Run the trained PPO policy on the [EzSpin balancing bot](https://github.com/sok-serey/ezspin_balancing_bot-)
(ESP32, MPU6050, two GM4108 BLDC motors on SimpleFOC).

The sketch **is EzSpin's own firmware** (`ezspin_robot_balancing.ino`) with the
policy added next to its cascaded PID. Hardware setup, IMU, CAN, Bluetooth,
gain tuning, enable/disable and loop timing are all EzSpin's code. `R` switches
between the RL policy and the original PID, so the PID stays available as a
known-good fallback. The policy runs on every IMU packet, at about 100 Hz, which is the
simulator's control rate.

```
deploy/
  export_policy.py          trained .zip -> ezspin_rl_balancer/policy_weights.h
  sync_ezspin.sh            copies EzSpin's imu/can/pinouts + MPU6050 library into the sketch
  ezspin_rl_balancer/
    ezspin_rl_balancer.ino  EzSpin's .ino + RL additions (diff it against the original)
    rl_config.h             sign/axis mapping, volts per action, safety limits
    policy.h / policy.cpp   network forward pass (10 -> 64 -> 64 -> 2, tanh)
    policy_weights.h        generated weights + self-test vectors
```

Changes from EzSpin's `.ino`:
- **Starts disabled.** `balancing_enabled = false` is the only original line changed.
- **RL controller:** `readObservation()`, `rlUpdate()` and `rlLog()`, plus an
  `else if (use_rl)` branch in `loop()` beside the PID branch.
- **Safe enable:** in RL mode, `E` is refused unless the robot is held near
  balance, and the motors cut off past 0.6 rad, the same limit used in training.
- **New commands:** `R`, `L`, `Z` and `AV` added to EzSpin's `handleTuning()`.
- **Self-test:** the network is checked at boot.

## ⚠️ Read first: this policy was trained for a different robot

`runs/ppo_full` was trained on the model from `cad/bot_balancing_urdf`
(0.67 kg, 34 mm wheels, centre of mass behind the axle so it balances at an 18°
lean, 0.3 N·m placeholder motors). EzSpin has heavier GM4108 motors, different
wheels and a different mass distribution, and it balances near upright. The
firmware shifts the pitch so the policy sees its own balance angle, but the
dynamics still differ, so **expect this policy to fail on EzSpin**. Use it to
test the pipeline: signs, the dry run, safety cut-off and timing.

To get a policy that can actually balance EzSpin:
1. Change `balance_bot/assets/balance_bot.xml` to EzSpin's real numbers: total
   mass, chassis centre of mass and inertia (from `CAD/*.SLDPRT` or by
   measuring), wheel radius, axle track, and `gear` = torque at action 1.0.
2. The real motors are voltage-driven, so torque drops with speed (back-EMF).
   Add that to the env, or at least randomize motor strength.
3. Add 10–20 ms of action delay in the env (IMU DMP plus loop latency).
4. Retrain, export again, then flash.

## 1. Build

```bash
git clone https://github.com/sok-serey/ezspin_balancing_bot-.git ../ezspin_balancing_bot-   # if not already cloned
deploy/sync_ezspin.sh                                              # copy EzSpin drivers into the sketch
python deploy/export_policy.py runs/ppo_full/best_model.zip        # add --command-vel if trained with it
```

`export_policy.py` checks the numpy forward pass against SB3 on 2000 simulator
observations before writing the header. The firmware runs the same test vectors
on boot and halts on a mismatch.

Flash with the Arduino IDE (open `deploy/ezspin_rl_balancer/ezspin_rl_balancer.ino`)
or arduino-cli:

```bash
arduino-cli core install esp32:esp32@3.0.7            # SimpleFOC 2.4 needs core 3.x
arduino-cli lib install "Simple FOC" "ESP32-TWAI-CAN"
arduino-cli compile -b esp32:esp32:esp32 deploy/ezspin_rl_balancer
arduino-cli upload  -b esp32:esp32:esp32 -p /dev/ttyUSB0 deploy/ezspin_rl_balancer
arduino-cli monitor -p /dev/ttyUSB0 -c baudrate=250000
```

Checked to compile with esp32 core 3.0.7, Simple FOC 2.4.0 and ESP32-TWAI-CAN 1.0.1.

## 2. Commands

Serial monitor at 250000 baud, or the Bluetooth terminal `FOCBalancer`.
All of EzSpin's commands still work, and the robot boots **disabled** in RL mode.

| Command | Action |
|---|---|
| `E` / `D` | Enable / disable (EzSpin). In RL mode, `E` is refused unless pitch is within 0.15 rad of balance |
| `SP` `SI` `SD` `VP` `VI` `FC` | PID gains (EzSpin, used in PID mode) |
| `?` | Gains and status (EzSpin), plus the RL controller state |
| `R` | Toggle RL policy / PID (only while disabled) |
| `L` | Toggle RL CSV log at about 20 Hz: `t_ms`, 10 obs, 2 actions, enabled. It also runs while disabled, so it works as a dry run |
| `Z` | Current pitch becomes the RL balance point (hold the robot there first) |
| `AV<volts>` | Volts per unit of RL action (default 6, which is also the PID's limit) |

CAN works as in EzSpin: `0x010` enables or disables, and `0x020` carries the velocity command.
In RL mode, linear.x is used only if exported with `--command-vel`, and angular.z is ignored.

## 3. Calibration (robot disabled, `L` on)

Every sign has to match the simulator, or the policy will push the robot over
instead of catching it. "Forward" means the way positive voltage drives the
robot, which is the same convention as EzSpin's working PID. Fix any wrong row in `rl_config.h`.

| Do this | Expect | If wrong, flip |
|---|---|---|
| tilt the top forward | `pitch` increases | `PITCH_SIGN` |
| tilt the top forward | `pitch_rate` positive while moving | `GYRO_PITCH_SIGN` (or `GYRO_PITCH_AXIS`) |
| tilt the top to the right | `roll` and `roll_rate` positive | `ROLL_SIGN`, `GYRO_ROLL_SIGN` |
| push it forward along the floor | `wheel0` and `wheel1` positive | `FORWARD_SIGN` |
| turn it left in place by hand (CCW from above) | `yaw_rate` positive, `wheel0` positive, `wheel1` negative | `GYRO_YAW_SIGN`; `SLOT0_MOTOR` (1 ↔ 2) if the wheels are swapped |

Then hold the robot at the point where it balances on its own, send `Z`, and
check that `?` shows `rl_pitch_err` ≈ 0.

## 4. First run

1. **Dry run:** with the robot disabled and `L` on, tilt it by hand. When it tips
   forward, both `act0` and `act1` should go positive, driving the wheels under
   it. If they go the other way, one of the signs above is wrong.
2. **PID check:** `R` to switch to PID, then `E`. EzSpin's original controller
   should balance as before. This confirms the hardware and wiring. Then `D`, and
   `R` again to go back to RL.
3. **Live run (RL):** hold the robot upright with the wheels on the floor, have a
   hand ready to catch it, send `E`, and release gently. `D` stops it.
4. If it oscillates or is sluggish, try `AV` between 3 and 6. If it never
   balances, retrain with EzSpin's model (see the warning above).
