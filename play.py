"""Run a trained policy in the MuJoCo viewer.

    python play.py runs/<run>/best_model.zip
    python play.py runs/<run>/best_model.zip --cmd-vel 0.3
    python play.py runs/<run>/best_model.zip --record video.mp4   # save a video instead of opening the viewer
"""

import argparse

import gymnasium as gym
from stable_baselines3 import PPO

import balance_bot  # noqa: F401


def main():
    p = argparse.ArgumentParser()
    p.add_argument("model", nargs="?", default=None, help="path to a saved SB3 .zip")
    p.add_argument("--episodes", type=int, default=5)
    p.add_argument("--cmd-vel", type=float, default=None, help="fixed forward speed command (m/s)")
    p.add_argument("--n-robots", type=int, default=1, help="number of parallel robots to view (e.g. 8)")
    p.add_argument("--record", default=None, help="render off-screen and save to this .mp4/.gif (needs imageio[ffmpeg])")
    p.add_argument("--fps", type=int, default=50, help="video frame rate when recording")
    p.add_argument("--push", action="store_true", help="enable random push disturbances")
    args = p.parse_args()

    if args.n_robots > 1 or args.model is None:
        import sys
        import play_parallel
        sys.argv = ["play_parallel.py"]
        if args.model:
            sys.argv.append(args.model)
        sys.argv.extend(["--n-robots", str(args.n_robots)])
        if args.cmd_vel is not None:
            sys.argv.extend(["--cmd-vel", str(args.cmd_vel)])
        play_parallel.main()
        return

    model = PPO.load(args.model, device="cpu")
    obs_dim = model.observation_space.shape[0]
    if obs_dim == 10:
        obs_mode = "full"
        command_vel = False
    elif obs_dim == 5:
        if args.cmd_vel is not None:
            obs_mode = "robot"
            command_vel = True
        else:
            obs_mode = "robot_pos"
            command_vel = False
    elif obs_dim == 6:
        obs_mode = "robot_pos"
        command_vel = True
    else:
        obs_mode = "robot"
        command_vel = False

    record = args.record is not None
    env = gym.make(
        "BalanceBot-v0",
        render_mode="rgb_array" if record else "human",
        command_vel=command_vel,
        obs_mode=obs_mode,
        push_disturbances=args.push,
        **({"width": 960, "height": 544} if record else {}),
    )
    if record:
        # Follow the robot with a tracking camera (type 2 = mjCAMERA_TRACKING).
        env.unwrapped.mujoco_renderer.default_cam_config = {
            "type": 2, "trackbodyid": 1, "distance": 0.75, "elevation": -12.0, "azimuth": 125.0,
        }
        frame_every = max(1, round(1.0 / (env.unwrapped.dt * args.fps)))
        frames = []

    for ep in range(args.episodes):
        obs, _ = env.reset()
        if args.cmd_vel is not None:
            env.unwrapped.cmd_vel = args.cmd_vel
        total, steps, done = 0.0, 0, False
        while not done:
            action, _ = model.predict(obs, deterministic=True)
            obs, reward, terminated, truncated, _ = env.step(action)
            if record and steps % frame_every == 0:
                frames.append(env.render())
            total += reward
            steps += 1
            done = terminated or truncated
        print(f"episode {ep}: return={total:.1f} steps={steps} fell={terminated}")
    env.close()

    if record:
        import imageio.v2 as imageio

        if args.record.lower().endswith(".gif"):
            imageio.mimsave(args.record, frames, duration=1000 / args.fps, loop=0)
        else:
            imageio.mimsave(args.record, frames, fps=args.fps, quality=7, macro_block_size=8)
        print(f"saved {len(frames)} frames to {args.record}")


if __name__ == "__main__":
    main()
