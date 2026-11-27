"""
Train a command-conditioned balancing and steering policy with PPO in MuJoCo.

Usage:
    python cmd_mission/train_cmd.py --timesteps 2000000 --n-envs 8
"""

from __future__ import annotations

import argparse
from datetime import datetime
from pathlib import Path
import sys

import gymnasium as gym
from stable_baselines3 import PPO
from stable_baselines3.common.callbacks import CheckpointCallback, EvalCallback
from stable_baselines3.common.env_util import make_vec_env
from stable_baselines3.common.vec_env import SubprocVecEnv

# Ensure workspace root is in sys.path
WORKSPACE_ROOT = Path(__file__).resolve().parent.parent
if str(WORKSPACE_ROOT) not in sys.path:
    sys.path.insert(0, str(WORKSPACE_ROOT))

from cmd_mission.env_cmd import BalanceBotCmdEnv, DomainRandomConfig
import cmd_mission.export_cmd as export_cmd


class EvalCommandWrapper(gym.Wrapper):
    """Cycles through benchmark command scenarios: forward, backward, turns, and standstill."""

    def __init__(self, env):
        super().__init__(env)
        self.test_scenarios = [
            (0.6, 0.0),    # Scenario 1: Moderate Forward
            (-0.6, 0.0),   # Scenario 2: Moderate Backward
            (0.0, 0.6),    # Scenario 3: Turn Right
            (0.0, -0.6),   # Scenario 4: Turn Left
            (0.0, 0.0),    # Scenario 5: Standstill Position Holding
        ]
        self._scenario_idx = 0

    def reset(self, **kwargs):
        v, y = self.test_scenarios[self._scenario_idx % len(self.test_scenarios)]
        self._scenario_idx += 1
        obs, info = self.env.reset(**kwargs)
        self.unwrapped._cmd_vel = float(v)
        self.unwrapped._cmd_yaw = float(y)
        obs[4] = float(v)
        obs[5] = float(y)
        return obs, info


def make_env_factory(domain_rand: DomainRandomConfig | None):
    def _init():
        return BalanceBotCmdEnv(domain_rand=domain_rand)
    return _init


def main():
    parser = argparse.ArgumentParser(description="Train Command-Velocity Balance Bot Policy")
    parser.add_argument("--timesteps", type=int, default=2_000_000, help="Total training timesteps")
    parser.add_argument("--n-envs", type=int, default=8, help="Number of parallel environments")
    parser.add_argument("--seed", type=int, default=42, help="Random seed")
    parser.add_argument("--no-dr", action="store_true", help="Disable domain randomization")
    parser.add_argument("--run-dir", type=Path, default=None, help="Output directory for run")
    parser.add_argument("--device", default="auto", help="Compute device (auto/cpu/cuda)")
    args = parser.parse_args()

    run_dir = args.run_dir or (Path("cmd_mission") / "runs" / f"cmd_{datetime.now().strftime('%Y%m%d_%H%M%S')}")
    run_dir.mkdir(parents=True, exist_ok=True)
    tb_dir = run_dir / "tb"
    checkpoints_dir = run_dir / "checkpoints"
    checkpoints_dir.mkdir(parents=True, exist_ok=True)

    print("=" * 65)
    print(f"  Training Command-Velocity Balance Bot (6 Obs -> 2 Actions)")
    print(f"  Target Run Directory: {run_dir}")
    print(f"  Environments: {args.n_envs} parallel")
    print(f"  Domain Randomization: {'Disabled' if args.no_dr else 'Enabled'}")
    print("=" * 65)

    dr_config = None if args.no_dr else DomainRandomConfig()

    env = make_vec_env(
        make_env_factory(dr_config),
        n_envs=args.n_envs,
        seed=args.seed,
        vec_env_cls=SubprocVecEnv if args.n_envs > 1 else None,
    )

    def make_eval_env():
        return EvalCommandWrapper(BalanceBotCmdEnv(domain_rand=None))

    eval_env = make_vec_env(
        make_eval_env,
        n_envs=1,
        seed=args.seed + 100,
    )

    eval_cb = EvalCallback(
        eval_env,
        best_model_save_path=str(run_dir),
        log_path=str(run_dir),
        eval_freq=max(10_000 // args.n_envs, 1),
        n_eval_episodes=5,
        deterministic=True,
        render=False,
    )

    ckpt_cb = CheckpointCallback(
        save_freq=max(100_000 // args.n_envs, 1),
        save_path=str(checkpoints_dir),
        name_prefix="model",
    )

    model = PPO(
        "MlpPolicy",
        env,
        learning_rate=3e-4,
        n_steps=2048,
        batch_size=64,
        n_epochs=10,
        gamma=0.99,
        gae_lambda=0.95,
        clip_range=0.2,
        ent_coef=0.005,
        vf_coef=0.5,
        max_grad_norm=0.5,
        tensorboard_log=str(tb_dir),
        policy_kwargs=dict(net_arch=dict(pi=[64, 64], vf=[64, 64])),
        verbose=1,
        seed=args.seed,
        device=args.device,
    )

    try:
        model.learn(
            total_timesteps=args.timesteps,
            callback=[eval_cb, ckpt_cb],
            progress_bar=False,
        )
    except KeyboardInterrupt:
        print("\nTraining interrupted by user. Saving current weights...")

    final_zip = run_dir / "final_model.zip"
    model.save(str(final_zip))
    print(f"\nSaved final model: {final_zip}")

    env.close()
    eval_env.close()

    # Automatically export to ONNX & C header (actor.h)
    best_zip = run_dir / "best_model.zip"
    source_model = best_zip if best_zip.is_file() else final_zip

    print("\nExporting policy to ONNX and pure C header...")
    onnx_path = run_dir / "actor_cmd.onnx"
    header_path = run_dir / "actor.h"

    export_cmd.export_sb3_to_onnx(source_model, onnx_path)
    export_cmd.export_sb3_to_c(source_model, header_path)

    # Also copy actor.h to firmware folder for easy flashing
    firmware_actor = Path("cmd_mission") / "firmware_ezspin_rc" / "actor.h"
    if firmware_actor.parent.is_dir():
        import shutil
        shutil.copyfile(header_path, firmware_actor)
        print(f"Copied {header_path} -> {firmware_actor}")

    print("\nTraining & Export pipeline complete!")


if __name__ == "__main__":
    main()

