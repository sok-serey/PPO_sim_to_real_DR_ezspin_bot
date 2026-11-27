# Sim-to-Real PPO for a Two-Wheel Self-Balancing Robot

**Train in MuJoCo with domain randomization → run the same neural network on an ESP32 → drive it from your phone.**

A complete sim-to-real reinforcement learning pipeline for the EzSpin two-wheel balancing robot:
CAD → MuJoCo model → Gymnasium environment → PPO (Stable-Baselines3) → ONNX → dependency-free C header → ESP32 firmware.
The policy is trained only in simulation and deployed to the real robot **with no fine-tuning on hardware**.

## Demo: simulation → real robot

| Simulation (MuJoCo) | Real robot |
|:---:|:---:|
| [<img src="docs/media/sim_play_preview.gif" width="420" alt="Trained PPO policy balancing in MuJoCo">](docs/media/sim_play.mp4) | [<img src="docs/media/real_robot_preview.gif" width="420" alt="Real EzSpin robot balancing and driven from a phone">](docs/media/real_robot_test.mp4) |
| `play.py` running the trained weights (`runs/ppo_pos_stay_origin`) with domain randomization and random pushes. 10 s episode, no falls. | The same kind of policy running on the ESP32: the robot balances while being driven with the phone thumbstick over Wi-Fi (Stage 2). |
| [▶ Full video (MP4)](docs/media/sim_play.mp4) | [▶ Full video (MP4)](docs/media/real_robot_test.mp4) |

Re-create the simulation clip yourself:

```bash
python play.py runs/ppo_pos_stay_origin/best_model.zip --episodes 1 --push --record sim_play.mp4
```

## Highlights

- **Two stages, both running on hardware**
  - **Stage 1: balance & hold position.** 5 observations, keeps the robot upright and returns it to where it started.
  - **Stage 2: RC driving.** 6 observations, tracks forward-velocity and yaw-rate commands sent from a phone thumbstick over Wi-Fi.
- **Real-robot-matched observations.** The policy only sees what the robot can measure: IMU pitch, gyro pitch rate and wheel encoder speeds.
- **Heavy domain randomization** of mass, friction, centre of mass, joint damping, motor gains, deadband, actuator lag, sensor bias and noise, and random pushes.
- **No ML runtime on the MCU.** The 64×64 MLP is exported to a plain C header (`actor.h`) and runs at 100 Hz on the ESP32.
- **Tooling:** parallel multi-robot MuJoCo viewer, browser-based three.js viewer, keyboard teleoperation in sim, live training watcher, and an Android RC app.

## Pipeline

```mermaid
flowchart LR
    A["SolidWorks CAD<br/>URDF export"] --> B["MuJoCo MJCF<br/>balance_bot.xml"]
    B --> C["Gymnasium env<br/>+ domain randomization"]
    C --> D["PPO training<br/>Stable-Baselines3"]
    D --> E["best_model.zip"]
    E --> F["ONNX export"]
    F --> G["actor.h<br/>pure-C MLP"]
    G --> H["ESP32 firmware<br/>SimpleFOC + MPU6050"]
    H --> I(("Real robot"))
    P["Phone thumbstick<br/>Wi-Fi WebSocket"] -. "Stage 2: v, ω commands" .-> H
```

## Results

| | Stage 1: balance & hold | Stage 2: RC velocity / yaw |
|---|---|---|
| Policy input | `pitch, pitch_rate, ω_L, ω_R, x` (5) | `pitch, pitch_rate, ω_L, ω_R, v_cmd, ω_cmd` (6) |
| Network | MLP 64 × 64, tanh | MLP 64 × 64 (separate π / V) |
| Training | 1.5 M steps, 8 parallel envs | 1.0 M steps, 8 parallel envs |
| Sim evaluation | Full 1000-step episode, every evaluation (best mean reward 917.6) | Full 1000-step episode in all 5 benchmark scenarios: forward, backward, turn L/R, standstill (mean reward 3850.7) |
| Deployed model | [`runs/ppo_pos_stay_origin/`](runs/ppo_pos_stay_origin) | [`cmd_mission/runs/cmd_v2/`](cmd_mission/runs/cmd_v2) |
| Firmware | [`firmware/ezspin_robot_balancing/`](firmware/ezspin_robot_balancing) | [`cmd_mission/firmware_ezspin_rc/`](cmd_mission/firmware_ezspin_rc) |

## Closing the sim-to-real gap

| Technique | Where |
|---|---|
| Observations limited to on-board sensors (MPU6050 + wheel encoders), with per-episode calibration bias and Gaussian noise | [`balance_bot/env.py`](balance_bot/env.py) |
| Dynamics randomization: mass ±20 %, ground friction ±40 %, CoM offset ±6 mm, wheel damping ×0.7–1.5, static friction | `reset_model()` |
| Actuator randomization: per-wheel motor gain ±15 %, deadband up to 0.03, first-order lag up to 0.25 | `step()` |
| Sensor bias: pitch ±2°, gyro ±1.1 °/s, wheel speed, position | `reset_model()` |
| Random horizontal pushes of 1–2.5 N on the chassis | `step()` |
| Equilibrium mapping: the CAD model balances at a 0.31 rad lean, and the firmware adds `sim_pitch_eq` so the real robot's upright maps to the sim's equilibrium | firmware `.ino` |
| On-robot pitch-zero calibration (`C` command, stored in flash) | firmware `.ino` |
| Action low-pass filter, torque scaling, ±6 V clamp, fall cutoff at 0.6 rad | firmware `.ino` |
| Command slew-rate limiting for smooth RC driving | `firmware_ezspin_rc.ino` |

## Repository layout

```
├── balance_bot/                 MuJoCo robot model + Gymnasium env (BalanceBot-v0)
│   ├── assets/balance_bot.xml   MJCF converted from the URDF
│   ├── assets/meshes/           STL meshes
│   └── env.py                   env, reward, domain randomization
├── train.py                     Stage 1: PPO training (auto-exports ONNX + C header)
├── test_policy.py               Stage 1: viewer / headless benchmark / push test
├── play.py, play_parallel.py    MuJoCo viewer (single robot or N robots in parallel)
├── web_viewer.py, web/          Browser three.js viewer (no GPU needed on the server)
├── export_onnx.py, onnx_to_c.py SB3 .zip → ONNX → C header
├── firmware/
│   └── ezspin_robot_balancing/  Stage 1 ESP32 firmware (Arduino, SimpleFOC)
├── cmd_mission/                 Stage 2: command-velocity RC driving
│   ├── env_cmd.py               6-obs env with velocity + yaw tracking
│   ├── train_cmd.py             training (auto-exports actor.h into the firmware)
│   ├── test_cmd.py              keyboard teleoperation in MuJoCo
│   ├── watch_train.py           live viewer while training
│   ├── web_viewer_cmd.py        browser viewer
│   ├── firmware_ezspin_rc/      Stage 2 ESP32 firmware (Wi-Fi AP + phone joystick)
│   └── android_app/             Android RC app (or install the web page as a PWA)
├── cad/bot_balancing_urdf/      SolidWorks URDF export (source of the model)
└── runs/                        trained policies (deployed models + the original 10-obs baseline)
```

## Quick start

```bash
git clone https://github.com/sok-serey/PPO_sim_to_real_DR_ezspin_bot.git
cd PPO_sim_to_real_DR_ezspin_bot

python -m venv .venv
.venv\Scripts\activate            # Windows
# source .venv/bin/activate       # Linux / macOS
pip install -r requirements.txt
```

### Watch the trained policies

```bash
python test_policy.py                           # Stage 1, MuJoCo viewer
python test_policy.py --no-render --steps 1000  # Stage 1, headless benchmark
python play_parallel.py runs/ppo_pos_stay_origin/best_model.zip --n-robots 8
python cmd_mission/test_cmd.py                  # Stage 2, drive with W/A/S/D
python web_viewer.py                            # browser viewer at http://localhost:9000
```

> **macOS:** use `mjpython` instead of `python` for anything that opens the MuJoCo viewer.

### Train

```bash
# Stage 1: balance + hold position (5 obs)
python train.py --timesteps 2000000 --n-envs 8 --obs-mode robot_pos

# Stage 2: RC velocity / yaw commands (6 obs)
python cmd_mission/train_cmd.py --timesteps 2000000 --n-envs 8

tensorboard --logdir runs        # or cmd_mission/runs
```

Training saves `best_model.zip` / `final_model.zip` and exports `.onnx` and a C header automatically.
Stage 2 also copies `actor.h` straight into `cmd_mission/firmware_ezspin_rc/`.

### Export manually

```bash
python export_onnx.py runs/<run>/best_model.zip                 # → .onnx + .h
python onnx_to_c.py runs/<run>/best_model.onnx firmware/ezspin_robot_balancing/actor.h
python cmd_mission/export_cmd.py cmd_mission/runs/<run>/best_model.zip
```

## Deploy to the robot

1. Copy the exported `actor.h` into the firmware folder (Stage 2 training does this for you).
2. Open the sketch in the Arduino IDE and flash the ESP32. Libraries: SimpleFOC and ESP32-TWAI-CAN, plus ESPAsyncWebServer and ArduinoJson for Stage 2.
   - Stage 1: `firmware/ezspin_robot_balancing/ezspin_robot_balancing.ino`
   - Stage 2: `cmd_mission/firmware_ezspin_rc/firmware_ezspin_rc.ino`
3. Hold the robot upright and send `C` over serial to calibrate pitch zero (saved to flash).
   - Stage 1 also has `?` status, `M` motor direction, `G` gyro sign and `S<scale>` power.
   - Stage 2 starts with the motors off: `C` calibrates and starts, `E` enables, `D` disables.
4. **Stage 2:** connect your phone to the `BalanceBot` Wi-Fi network, open `http://192.168.4.1`, and drive with the thumbstick.
   See [`cmd_mission/README.md`](cmd_mission/README.md) for details.

## Simulation model

| | |
|---|---|
| Robot | 0.666 kg total, wheel radius 34 mm, track width 117 mm (from the CAD/URDF) |
| Physics | MuJoCo, 500 Hz (`timestep 0.002`, implicitfast) |
| Control | 100 Hz (`frame_skip 5`), episodes of 1000 steps |
| Action | left/right wheel torque in [-1, 1] |
| Termination | pitch error or roll > 0.6 rad; Stage 1 also stops past 0.8 m from the origin |

The CAD centre of mass sits ~3 cm behind the axle, so the model balances at a lean of about **0.31 rad (18°)**.
The env computes this as `pitch_eq`, and the firmware offsets real readings by the same amount.

## Acknowledgements

- Initial MuJoCo model, Gymnasium environment and PPO pipeline by [m-dear](https://github.com/m-dear) ([balance_bot_rl](https://github.com/m-dear/balance_bot_rl)).
- [MuJoCo](https://mujoco.org), [Gymnasium](https://gymnasium.farama.org), [Stable-Baselines3](https://stable-baselines3.readthedocs.io), [SimpleFOC](https://simplefoc.com), and the I2Cdev / MPU6050 library by Jeff Rowberg (bundled under the firmware `src/` folders).
