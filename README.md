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
deploy/                    Run the policy on the EzSpin robot (ESP32 firmware + exporter)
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

## Play

```bash
python play.py runs/<run>/best_model.zip      # Linux
mjpython play.py runs/<run>/best_model.zip    # macOS: the viewer needs mjpython
mjpython play.py runs/<run>/best_model.zip --cmd-vel 0.3   # if trained with --command-vel
```

**macOS note:** use `mjpython` (installed with the `mujoco` package) for anything
that opens the viewer. Training runs with plain `python`. On Apple Silicon keep
`--device cpu`, because small MLP policies train faster on CPU than on MPS.

## Deploy to the real robot

See [deploy/README.md](deploy/README.md): export the policy to a C header, flash the
EzSpin ESP32 firmware, and calibrate the signs before enabling.

```bash
deploy/sync_ezspin.sh
python deploy/export_policy.py runs/ppo_full/best_model.zip
```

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
| Observation (10) | pitch, roll, pitch rate, roll rate, yaw rate, 2 wheel velocities, velocity command, previous action |
| Reward | upright bonus − pitch, pitch rate, speed-tracking error, yaw rate, effort and action-change penalties; −10 on fall |
| Termination | pitch error or \|roll\| > 0.6 rad; truncated at 1000 steps (10 s) |
| Randomization | initial lean ±0.15 rad, heading, mass ±20 %, friction ±30 %, COM ±5 mm, sensor noise |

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
