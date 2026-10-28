"""Run a trained policy in the MuJoCo viewer.

    python play.py runs/<run>/best_model.zip
    python play.py runs/<run>/best_model.zip --cmd-vel 0.3
"""

import argparse

import gymnasium as gym
from stable_baselines3 import PPO

import balance_bot  # noqa: F401


def main():
    p = argparse.ArgumentParser()
    p.add_argument("model", help="path to a saved SB3 .zip")
    p.add_argument("--episodes", type=int, default=5)
    p.add_argument("--cmd-vel", type=float, default=None, help="fixed forward speed command (m/s)")
    args = p.parse_args()

    env = gym.make("BalanceBot-v0", render_mode="human", command_vel=args.cmd_vel is not None)
    model = PPO.load(args.model, device="cpu")

    for ep in range(args.episodes):
        obs, _ = env.reset()
        if args.cmd_vel is not None:
            env.unwrapped.cmd_vel = args.cmd_vel
        total, steps, done = 0.0, 0, False
        while not done:
            action, _ = model.predict(obs, deterministic=True)
            obs, reward, terminated, truncated, _ = env.step(action)
            total += reward
            steps += 1
            done = terminated or truncated
        print(f"episode {ep}: return={total:.1f} steps={steps} fell={terminated}")
    env.close()


if __name__ == "__main__":
    main()
