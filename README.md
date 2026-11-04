# balance_bot_rl

Train a two-wheel self-balancing robot in [MuJoCo](https://mujoco.org) with
reinforcement learning (PPO from Stable-Baselines3).

```
cad/bot_balancing_urdf/   original SolidWorks URDF export (source of truth for the model)
balance_bot/
  assets/balance_bot.xml   MJCF robot model converted from the URDF
  assets/meshes/           STL meshes from the export
  env.py                   Gymnasium env  (BalanceBot-v0)
train.py                   PPO training
play.py                    Watch a trained policy in the MuJoCo viewer
```

## Quick reference

```bash
source .venv/bin/activate

# Train in the background, log to a file
nohup python train.py --run-dir runs/ppo_full > runs/ppo_full.log 2>&1 &
tail -f runs/ppo_full.log                  # progress (Ctrl+C stops tail, not training)
grep "Eval num_timesteps" runs/ppo_full.log | tail -3   # latest eval scores
pgrep -af train.py                         # still training? (no output = done)

# Watch
nohup python web_viewer.py > runs/web_viewer.log 2>&1 &              # http://<machine-ip>:8000
nohup tensorboard --logdir runs --bind_all > runs/tensorboard.log 2>&1 &  # http://<machine-ip>:6006
python play.py runs/ppo_full/best_model.zip                          # MuJoCo desktop window
hostname -I                                # this machine's IP

# Stop background processes
pkill -f web_viewer.py; pkill -f tensorboard; pkill -f train.py

# Save a trained model to git (runs/ is ignored, so force-add)
git add -f runs/ppo_full/best_model.zip runs/ppo_full/final_model.zip
git commit -m "Update trained policy" && git push
```

A run is finished when the log ends with `Saved to runs/<run>`. Eval reward near
1000 means it balanced for the full 10 s episode every time.

## Setup

```bash
python3 -m venv .venv && source .venv/bin/activate   # or: uv venv && source .venv/bin/activate
pip install -r requirements.txt
```

## Look at the model

```bash
python -m mujoco.viewer --mjcf=balance_bot/assets/balance_bot.xml    # Linux
mjpython -m mujoco.viewer --mjcf=balance_bot/assets/balance_bot.xml  # macOS
```

## Train

```bash
python train.py                        # 2M steps, 8 parallel envs
python train.py --timesteps 300000     # quick run, already balances (~3-5 min on CPU)
python train.py --command-vel          # also learn to drive at a commanded forward speed
tensorboard --logdir runs
```

Models are saved to `runs/<run>/best_model.zip` and `final_model.zip`.
ONNX (`.onnx`) and C header (`.h`) models are automatically exported at the end of training.

## Export to ONNX & C Header

```bash
# Export SB3 .zip to ONNX and pure C header (.h):
python export_onnx.py runs/<run>/best_model.zip

# Or convert any existing ONNX to C header:
python onnx_to_c.py runs/<run>/best_model.onnx firmware/actor.h
```

## Play & Parallel 3D Viewer

```bash
# View 8 robots balancing in parallel in MuJoCo:
python play_parallel.py                           # auto-watches newest trained policy
python play_parallel.py runs/<run>/best_model.zip # specific model with 8 robots

# Or via play.py:
python play.py runs/<run>/best_model.zip --n-robots 8
python play.py runs/<run>/best_model.zip          # single robot
```

**macOS note:** use `mjpython` (installed with the `mujoco` package) for anything
that opens the viewer. Training runs with plain `python`. On Apple Silicon keep
`--device cpu`, because small MLP policies train faster on CPU than on MPS.

## Web viewer

Watch the newest trained policy in a browser from any device on your network
(it reloads automatically while training). No GPU or display is needed on the
server, because the browser renders the STL meshes with three.js.

```bash
python web_viewer.py                    # http://<machine-ip>:8000
tensorboard --logdir runs --bind_all    # http://<machine-ip>:6006
```

## Environment

| | |
|---|---|
| Control rate | 100 Hz (sim 500 Hz, frame_skip 5) |
| Action (2) | left/right wheel torque, normalized to [-1, 1] (±0.3 N·m per wheel) |
| Observation (4) | `[pitch, pitch_rate, left_wheel_vel * 0.1, right_wheel_vel * 0.1]` (real-robot matched; +1 if `--command-vel`) |
| Reward | upright bonus − pitch error, pitch rate, speed-tracking error, yaw rate, effort and action-change penalties; −10 on fall |
| Termination | pitch error or \|roll\| > 0.6 rad; truncated at 1000 steps (10 s) |
| Domain Randomization | mass (±20%), ground friction (±40%), COM offset (±6 mm), joint damping & stiction, asymmetric motor scales (±15%), motor deadband, actuator lag, sensor calibration biases (pitch ±2°, gyro ±1.1°/s), Gaussian sensor noise, random external impulse pushes |

Observations use only what a real robot can measure (IMU and wheel encoders),
so a policy can later be moved to hardware.

## Robot model notes

Masses, inertias and meshes come from the URDF (total 0.666 kg, wheel radius
0.034 m, track 0.117 m).

- **The robot balances at a lean.** The base's centre of mass is 3 cm behind the
  axle (URDF `x = -0.0296`), so equilibrium is at a pitch of about **0.31 rad (18°)**.
  The env computes this as `pitch_eq` and rewards staying near it. If the real
  robot stands closer to vertical, the CAD mass properties are off. Fix the
  `<inertial>` of `chassis` in `balance_bot.xml`.
- **Motor torque:** `gear="0.3"` is a placeholder (N·m at full command). Set it
  to your motor's stall torque × gear ratio, otherwise the policy will not transfer.
- The URDF's `left_wheel_link` is on −y and `right_wheel_link` on +y. Check
  this against your wiring.
