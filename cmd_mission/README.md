# Command-Velocity Balance Bot Mission (`cmd_mission/`)

This directory contains the complete pipeline for training a 2-wheeled self-balancing robot with continuous forward/backward velocity and turning (yaw rate) commands, teleoperating it in 3D simulation with keyboard controls, and driving it in real life over a phone-controlled WiFi touch thumbstick.

---

## 1. Observation & Action Space

### Observation Vector (6 inputs)
```text
obs[0] = pitch angle (rad) - complementary filter (accel + gyro)
obs[1] = pitch rate (rad/s) from IMU gyro
obs[2] = left wheel angular velocity (rad/s)
obs[3] = right wheel angular velocity (rad/s)
obs[4] = commanded forward velocity (v_cmd in [-1.0, 1.0])
obs[5] = commanded yaw rate (omega_cmd in [-1.0, 1.0])
```

### Action Vector (2 outputs)
```text
action[0] = left motor normalized torque in [-1.0, 1.0]
action[1] = right motor normalized torque in [-1.0, 1.0]
```

---

## 2. Reward Design & Domain Randomization

The reward function follows your `balance_bot_env_cmd.py` design:
$$R = R_{\text{alive}} - P_{\text{pitch}} - P_{\text{pitch\_rate}} - P_{\text{action}} - P_{\text{smoothness}} - P_{\text{position}} + R_{\text{vel\_track}} + R_{\text{yaw\_track}}$$

* **Exponential Tracking Rewards:**
  $$R_{\text{vel\_track}} = 1.5 \cdot \exp\left(-\frac{(v_{\text{actual}} - v_{\text{target}})^2}{0.25}\right)$$
  $$R_{\text{yaw\_track}} = 1.0 \cdot \exp\left(-\frac{(\omega_{\text{actual}} - \omega_{\text{target}})^2}{0.25}\right)$$
* **Zero-Velocity Standstill Holding:**
  * When $v_{\text{cmd}} = 0$ and $\omega_{\text{cmd}} = 0$, the position penalty $P_{\text{position}}$ activates to hold the robot firmly in place. When driving, $P_{\text{position}} = 0$.
* **Domain Randomization (`DomainRandomConfig`):**
  * Random mass scaling, floor friction, motor gain variation (battery sag), tire ridges, action delay, IMU/encoder sensor noise, and horizontal bump forces.
  * Mid-episode command resampling (`cmd_resample_prob`) trains seamless transitions between driving forward, reversing, spinning, and stopping.

---

## 3. How to Train the Model

To launch training with 8 parallel environments:
```powershell
.venv\Scripts\python cmd_mission/train_cmd.py --timesteps 2000000 --n-envs 8
```

When training completes (or if you stop it with `Ctrl+C`), it automatically:
1. Saves `best_model.zip` and `final_model.zip` in `cmd_mission/runs/<run_name>/`
2. Exports `actor_cmd.onnx`
3. Generates the pure C neural network header `actor.h` (6 inputs, 2 outputs)
4. Copies `actor.h` into `cmd_mission/firmware_ezspin_rc/actor.h` ready for flashing!

---

## 4. How to Test & Teleoperate in 3D Simulation

Run the interactive viewer with keyboard controls:
```powershell
.venv\Scripts\python cmd_mission/test_cmd.py
```

### Keyboard Controls:
* **`W` / `Up Arrow`**: Increase forward speed ($v_{\text{cmd}} + 0.2$)
* **`S` / `Down Arrow`**: Increase reverse speed ($v_{\text{cmd}} - 0.2$)
* **`A` / `Left Arrow`**: Turn left ($\omega_{\text{cmd}} - 0.3$)
* **`D` / `Right Arrow`**: Turn right ($\omega_{\text{cmd}} + 0.3$)
* **`Space` / `X`**: Stop and hold position ($v_{\text{cmd}} = 0, \omega_{\text{cmd}} = 0$)
* **`Q`**: Quit simulation

---

## 5. ESP32 WiFi RC Firmware (`firmware_ezspin_rc/`)

The firmware runs a **Dual-Core FreeRTOS architecture**:
* **Core 0 (WiFi & WebServer):**
  * Spawns a WiFi Access Point: `SSID: BalanceBot`, open network by default (set `AP_PASSWORD` in the sketch to 8+ characters to protect it), IP: `192.168.4.1`.
  * Hosts [`index_html.h`](firmware_ezspin_rc/index_html.h) (interactive mobile touch thumbstick).
  * Streams `{ vel, yaw }` JSON packets over WebSocket at 20 Hz (every 50 ms).
  * Thread-safe atomic passing to Core 1 (`portENTER_CRITICAL`).
* **Core 1 (Real-Time Balancing & SimpleFOC):**
  * Fast FOC motor commutation and MPU6050 reading.
  * Feeds 6 observations into `actor_forward()`.
  * Emergency safety cutoff if tipped over ($> 35^\circ$).
  * Pitch zero calibration (`'C'` command) saved to Flash memory.

### Flashing & Driving the Robot:
1. In Arduino IDE, open:
   [`cmd_mission/firmware_ezspin_rc/firmware_ezspin_rc.ino`](firmware_ezspin_rc/firmware_ezspin_rc.ino)
2. Upload to your ESP32 board.
3. On your smartphone or laptop:
   * Connect to WiFi: **`BalanceBot`** (open network unless you set `AP_PASSWORD`).
   * Open your web browser to: **`http://192.168.4.1`**.
4. Use the on-screen touch thumbstick to drive and steer your robot!

