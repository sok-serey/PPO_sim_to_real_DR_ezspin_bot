# Deploy to the EzSpin robot

Run the trained PPO policy on the [EzSpin balancing bot](https://github.com/sok-serey/ezspin_balancing_bot-)
(ESP32, MPU6050, two GM4108 BLDC motors on SimpleFOC). The policy replaces
EzSpin's cascaded PID. The network runs on the ESP32 at 100 Hz, the same rate as
the simulator, and no PC is needed.

```
deploy/
  export_policy.py          trained .zip -> ezspin_rl_balancer/policy_weights.h
  sync_ezspin.sh            copies EzSpin's IMU/CAN/pinout drivers into the sketch
  ezspin_rl_balancer/
    ezspin_rl_balancer.ino  main sketch: same hardware setup as EzSpin, policy instead of PID
    rl_config.h             sign/axis mapping, volts per action, safety limits
    policy.h / policy.cpp   network forward pass (10 -> 64 -> 64 -> 2, tanh)
    policy_weights.h        generated weights + self-test vectors
```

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
The robot boots **disabled**.

| Command | Action |
|---|---|
| `E` | Enable. Refused unless pitch is within 0.15 rad of balance |
| `D` | Disable, motors 0 V |
| `T` | Dry run: policy runs and logs, motors stay at 0 V |
| `L` | Toggle a CSV log at 20 Hz: `t_ms`, 10 obs, 2 actions, enabled |
| `Z` | Current pitch becomes the balance point (hold the robot there first) |
| `BP<rad>` | Set the balance pitch |
| `AV<volts>` | Volts per unit action (default 6) |
| `J<volts>` | Jog both wheels for 0.5 s. Positive must drive **forward** |
| `K<volts>` | Jog slot 0 +V, slot 1 −V. Positive must turn **left** |
| `?` | Status and current observation |

CAN keeps EzSpin's IDs: `0x010` enables or disables, and `0x020` carries the velocity command
(linear.x is used only if exported with `--command-vel`; angular.z is ignored).
The robot also cuts the motors by itself if pitch or roll goes more than 0.6 rad
from balance, the same limit used in training.

## 3. Calibration (wheels off the ground)

Every sign has to match the simulator, or the policy will push the robot over
instead of catching it. Put the robot on a stand with the wheels free, send `L`,
and check each row. Fix any that is wrong in `rl_config.h`.

Pick a **forward** direction first. Everything else is defined from it.

| Do this | Expect | If wrong, flip |
|---|---|---|
| `J1` | both wheels spin as if driving forward | `FORWARD_SIGN` |
| during `J1` | `wheel0`, `wheel1` positive | `FORWARD_SIGN` (shaft velocity) |
| `K1` | robot would turn left (right wheel forward) | `SLOT0_MOTOR` (1 ↔ 2) |
| tilt the top forward | `pitch` increases | `PITCH_SIGN` |
| tilt the top forward | `pitch_rate` positive while moving | `GYRO_PITCH_SIGN` (or `GYRO_PITCH_AXIS`) |
| tilt the top to the right | `roll` and `roll_rate` positive | `ROLL_SIGN`, `GYRO_ROLL_SIGN` |
| rotate it left (CCW from above) | `yaw_rate` positive | `GYRO_YAW_SIGN` |

Then hold the robot at the point where it balances on its own, send `Z`, and
check that `?` shows `pitch_err` ≈ 0.

## 4. First run

1. **Dry run:** send `T` and `L`, then tilt the robot by hand. When it tips
   forward, both `act0` and `act1` should go positive, driving the wheels under
   it. If they go the other way, one of the signs above is wrong.
2. **Live run:** hold the robot upright with the wheels on the floor, have a
   hand ready to catch it, send `E`, and release gently. `D` stops it.
3. If it oscillates or is sluggish, try `AV` between 3 and 6. If it never
   balances, retrain with EzSpin's model (see the warning above).
