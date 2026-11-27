"""
Interactive 3D simulation & teleoperation test script for Command-Velocity Balance Bot.

Usage:
    # 1. Interactive 3D viewer with keyboard teleoperation:
    python cmd_mission/test_cmd.py

    # 2. Test a specific model:
    python cmd_mission/test_cmd.py cmd_mission/runs/<run>/best_model.zip

    # 3. Headless automated trajectory test:
    python cmd_mission/test_cmd.py --headless

Controls:
    [W] / [Up]    : Drive Forward (tap or hold)
    [S] / [Down]  : Brake / Reverse
    [A] / [Left]  : Steer Left
    [D] / [Right] : Steer Right
    [Space] / [X] : Immediate Emergency Stop
    [C]           : Toggle Auto-Brake (Spring RC mode) vs Cruise Control
    [Q] / [Esc]   : Quit test
"""

from __future__ import annotations

import argparse
from pathlib import Path
import sys
import time
import numpy as np

# Ensure workspace root in path
WORKSPACE_ROOT = Path(__file__).resolve().parent.parent
if str(WORKSPACE_ROOT) not in sys.path:
    sys.path.insert(0, str(WORKSPACE_ROOT))

from stable_baselines3 import PPO
from cmd_mission.env_cmd import BalanceBotCmdEnv

# Platform-specific non-blocking keyboard input
try:
    import msvcrt
    def get_key() -> str | None:
        if msvcrt.kbhit():
            ch = msvcrt.getch()
            if ch in (b'\x00', b'\xe0'):  # Special keys (arrows)
                ch2 = msvcrt.getch()
                if ch2 == b'H': return "UP"
                elif ch2 == b'P': return "DOWN"
                elif ch2 == b'K': return "LEFT"
                elif ch2 == b'M': return "RIGHT"
            try:
                return ch.decode("utf-8").lower()
            except Exception:
                return None
        return None
except ImportError:
    def get_key() -> str | None:
        return None


def find_default_model() -> Path:
    candidates = list(Path("cmd_mission/runs").glob("*/best_model.zip"))
    if not candidates:
        candidates = list(Path("cmd_mission/runs").glob("*/final_model.zip"))
    if candidates:
        candidates.sort(key=lambda p: p.stat().st_mtime, reverse=True)
        return candidates[0]
    raise FileNotFoundError("No trained cmd_vel model found in cmd_mission/runs/!")


def main():
    parser = argparse.ArgumentParser(description="Test Command-Velocity Balance Bot")
    parser.add_argument("model", nargs="?", default=None, help="Path to model .zip")
    parser.add_argument("--headless", action="store_true", help="Run without 3D viewer")
    parser.add_argument("--steps", type=int, default=5000, help="Max steps to run")
    parser.add_argument("--cruise", action="store_true", help="Start in Cruise Control mode instead of Auto-Brake")
    args = parser.parse_args()

    model_path = Path(args.model) if args.model else find_default_model()
    print("=" * 75)
    print(f" Loading Command-Conditioned Policy: {model_path}")
    print("=" * 75)

    model = PPO.load(str(model_path), device="cpu")
    render_mode = None if args.headless else "human"

    env = BalanceBotCmdEnv(render_mode=render_mode, max_steps=args.steps, domain_rand=None)
    obs, info = env.reset()

    cmd_vel = 0.0
    cmd_yaw = 0.0
    auto_brake = not args.cruise
    last_key_time = time.time()

    print("\n[Controls Active in Terminal]")
    print("  [W] Drive Forward  | [S] Brake / Reverse | [A] Turn Left | [D] Turn Right")
    print("  [Space] / [X] Emergency Stop (Holds Position)")
    print("  [C] Toggle Auto-Brake (Spring RC) Mode [Currently: " + ("ON - Auto-Brakes when released" if auto_brake else "OFF - Cruise Control") + "]")
    print("  [Q] Exit")
    print("-" * 75)
    print(f"{'Step':>6} | {'Cmd Vel':>8} | {'Act Vel':>8} | {'Cmd Yaw':>8} | {'Act Yaw':>8} | {'Pitch (deg)':>11} | {'Motor [L, R]':>15}")
    print("-" * 75)

    step = 0
    done = False

    while not done and step < args.steps:
        # Check for keyboard commands
        key = get_key()
        now = time.time()

        if key is not None:
            last_key_time = now
            if key in ("w", "UP"):
                cmd_vel = min(cmd_vel + 0.25, 0.8)
            elif key in ("s", "DOWN"):
                # If driving forward, first tap acts as brake to 0!
                if cmd_vel > 0.05:
                    cmd_vel = 0.0
                else:
                    cmd_vel = max(cmd_vel - 0.25, -0.8)
            elif key in ("a", "LEFT"):
                cmd_yaw = max(cmd_yaw - 0.4, -1.0)
            elif key in ("d", "RIGHT"):
                cmd_yaw = min(cmd_yaw + 0.4, 1.0)
            elif key in (" ", "x"):
                cmd_vel = 0.0
                cmd_yaw = 0.0
            elif key == "c":
                auto_brake = not auto_brake
                print(f"\n>>> Auto-Brake (Spring RC) Mode: {'ON (Auto-centers when released)' if auto_brake else 'OFF (Cruise Control)'}")
            elif key in ("q", "\x1b"):  # 'q' or ESC
                print("\nExiting interactive control.")
                break

        # Auto-Brake (Spring RC Mode): When no key pressed for >0.20s, decay back to 0 (like spring thumbsticks)
        if auto_brake and (now - last_key_time > 0.20):
            cmd_vel *= 0.85
            cmd_yaw *= 0.70
            if abs(cmd_vel) < 0.03:
                cmd_vel = 0.0
            if abs(cmd_yaw) < 0.03:
                cmd_yaw = 0.0

        # Override environment command with user input
        env._cmd_vel = float(cmd_vel)
        env._cmd_yaw = float(cmd_yaw)
        obs[4] = float(cmd_vel)
        obs[5] = float(cmd_yaw)

        # Policy forward pass
        action, _ = model.predict(obs, deterministic=True)
        obs, reward, terminated, truncated, info = env.step(action)
        step += 1

        pitch_deg = np.degrees(obs[0])
        vel_act = info["vel_actual"]
        yaw_act = info["yaw_actual"]

        if step % 25 == 0 or key is not None:
            print(
                f"{step:>6} | "
                f"{cmd_vel:>8.2f} | "
                f"{vel_act:>8.2f} | "
                f"{cmd_yaw:>8.2f} | "
                f"{yaw_act:>8.2f} | "
                f"{pitch_deg:>10.2f} deg | "
                f"[{action[0]:>6.2f}, {action[1]:>6.2f}]"
            )

        if terminated:
            print("\n[!] Robot tipped over! Resetting...")
            obs, info = env.reset()
            cmd_vel = 0.0
            cmd_yaw = 0.0

        if not args.headless:
            time.sleep(0.01)  # Pace to real-time (100 Hz simulation)

    env.close()
    print("\nSession ended.")


if __name__ == "__main__":
    main()
