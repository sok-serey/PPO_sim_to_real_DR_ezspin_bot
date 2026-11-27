"""
Live 3D Viewer to watch your robot learn during training in real-time.

It continuously monitors the active training directory, renders the robot
in the MuJoCo 3D viewer, and automatically hot-reloads the newest weights
whenever the training script saves a new best model or checkpoint.

Usage (open in a second terminal while train_cmd.py is running):
    python cmd_mission/watch_train.py
"""

from __future__ import annotations

import argparse
from pathlib import Path
import sys
import time

WORKSPACE_ROOT = Path(__file__).resolve().parent.parent
if str(WORKSPACE_ROOT) not in sys.path:
    sys.path.insert(0, str(WORKSPACE_ROOT))

import numpy as np
from stable_baselines3 import PPO
from cmd_mission.env_cmd import BalanceBotCmdEnv


def get_latest_model_path(run_dir: Path | None = None) -> tuple[Path, float]:
    """Finds the newest .zip model file in cmd_mission/runs/."""
    if run_dir is not None and run_dir.is_dir():
        candidates = list(run_dir.glob("*.zip")) + list((run_dir / "checkpoints").glob("*.zip"))
    else:
        candidates = list(Path("cmd_mission/runs").glob("**/*.zip"))

    if not candidates:
        raise FileNotFoundError("No model files found yet. Waiting for first checkpoint...")

    # Return newest file by modification timestamp
    newest = max(candidates, key=lambda p: p.stat().st_mtime)
    return newest, newest.stat().st_mtime


def main():
    parser = argparse.ArgumentParser(description="Watch Robot Learn Live in 3D Simulation")
    parser.add_argument("--run-dir", default=None, help="Specific run folder to watch")
    parser.add_argument("--fps", type=float, default=50.0, help="Target viewer playback FPS")
    args = parser.parse_args()

    target_run = Path(args.run_dir) if args.run_dir else None

    print("=" * 65)
    print("  Live Training Visualizer (MuJoCo 3D Viewer)")
    print("  Watching for new weights in cmd_mission/runs/...")
    print("=" * 65)

    # Wait for the first checkpoint to appear
    model_path = None
    last_mtime = 0.0
    while model_path is None:
        try:
            model_path, last_mtime = get_latest_model_path(target_run)
        except FileNotFoundError:
            print("Waiting for training to save the first checkpoint...", end="\r")
            time.sleep(2.0)

    print(f"\n[Loaded] Initial model: {model_path.name}")
    model = PPO.load(str(model_path), device="cpu")

    env = BalanceBotCmdEnv(render_mode="human", max_steps=2000, domain_rand=None)
    obs, info = env.reset()

    # Dynamic command patterns to showcase capability
    commands = [
        (0.0, 0.0, "Stand Still / Hold Position"),
        (0.4, 0.0, "Drive Forward (0.4 m/s)"),
        (-0.4, 0.0, "Reverse (-0.4 m/s)"),
        (0.0, 0.8, "Turn Left (0.8 rad/s)"),
        (0.0, -0.8, "Turn Right (-0.8 rad/s)"),
        (0.3, 0.6, "Curve Forward-Left"),
    ]
    cmd_idx = 0
    cmd_timer = 0
    step_delay = 1.0 / args.fps

    episode = 0
    print("\nVisualizer is running! Hot-reload active.")
    print("Press Ctrl+C in this terminal when you want to close the viewer.\n")

    try:
        while True:
            # Check if a newer model has been saved by training
            try:
                latest_path, latest_mtime = get_latest_model_path(target_run)
                if latest_mtime > last_mtime:
                    time.sleep(0.2)  # Short pause to ensure file write completed
                    model = PPO.load(str(latest_path), device="cpu")
                    last_mtime = latest_mtime
                    print(f"\n>>> [HOT-RELOAD] Loaded newer policy weights: {latest_path.name} <<<")
            except Exception:
                pass  # Ignore transient read locks during writing

            # Change command every 100 steps (~2 seconds)
            if cmd_timer % 100 == 0:
                v_cmd, y_cmd, desc = commands[cmd_idx % len(commands)]
                cmd_idx += 1
                env._cmd_vel = v_cmd
                env._cmd_yaw = y_cmd
                obs[4] = v_cmd
                obs[5] = y_cmd
                print(f"[Command] {desc} (v={v_cmd:+.2f}, yaw={y_cmd:+.2f})", end="\r")

            cmd_timer += 1

            action, _ = model.predict(obs, deterministic=True)
            obs, reward, terminated, truncated, info = env.step(action)

            if terminated or truncated:
                obs, info = env.reset()
                cmd_timer = 0
                episode += 1

            time.sleep(step_delay)

    except KeyboardInterrupt:
        print("\nClosing live visualizer.")
    finally:
        env.close()


if __name__ == "__main__":
    main()

