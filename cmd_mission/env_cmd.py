"""
Gymnasium environment for a two-wheeled self-balancing robot with continuous
velocity and yaw rate command tracking, domain randomization, and standstill position holding.

Observation Space (Box(6,)):
    0: Pitch angle (rad) - computed from IMU quaternion orientation
    1: Pitch rate (rad/s) around Y axis from gyro
    2: Left wheel rotational velocity * 0.1 (scaled rad/s)
    3: Right wheel rotational velocity * 0.1 (scaled rad/s)
    4: Commanded forward velocity normalized to [-1.0, 1.0]
    5: Commanded yaw rate normalized to [-1.0, 1.0]

Action Space (Box(2,)):
    Continuous motor effort normalized to [-1.0, 1.0] mapped to [left_motor, right_motor].
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from pathlib import Path
from typing import Any

import gymnasium as gym
from gymnasium import spaces
import mujoco
import mujoco.viewer
import numpy as np

PROJECT_ROOT = Path(__file__).resolve().parent.parent
DEFAULT_XML_PATH = PROJECT_ROOT / "balance_bot" / "assets" / "balance_bot.xml"


@dataclass
class DomainRandomConfig:
    """Configuration for domain randomization in BalanceBotCmdEnv."""
    pitch_noise_std_dev: float = 0.01
    pitch_rate_noise_std_dev: float = 0.02
    wheel_vel_noise_std_dev: float = 0.05
    action_delay_steps: int = 1
    action_delay_random: bool = True
    motor_noise_scale: float = 0.02
    push_prob: float = 0.015
    push_force_max_n: float = 2.0
    mass_scale_range: tuple[float, float] = (0.90, 1.10)
    friction_scale_range: tuple[float, float] = (0.8, 1.2)
    motor_gain_range: tuple[float, float] = (0.90, 1.10)
    cmd_vel_range: tuple[float, float] = (-1.0, 1.0)
    cmd_yaw_range: tuple[float, float] = (-1.0, 1.0)
    cmd_zero_prob: float = 0.25          # 25% chance command is (0, 0) to practice stillness
    cmd_resample_prob: float = 0.02      # ~every 1.5s mid-episode resample command


class BalanceBotCmdEnv(gym.Env):
    """Two-wheeled self-balancing robot with forward/backward velocity and turning command tracking."""

    metadata = {"render_modes": ["human", "rgb_array"], "render_fps": 50}

    def __init__(
        self,
        mjcf_path: str | Path | None = None,
        max_steps: int = 1000,
        render_mode: str | None = None,
        alive_bonus: float = 1.0,
        pitch_penalty_coef: float = 4.0,
        pitch_rate_penalty_coef: float = 0.05,
        action_penalty_coef: float = 0.01,
        smoothness_penalty_coef: float = 0.02,
        position_penalty_coef: float = 1.5,
        vel_reward_coef: float = 2.0,
        yaw_reward_coef: float = 1.0,
        sigma_vel: float = 0.20,
        sigma_yaw: float = 0.25,
        vel_max: float = 0.7,              # Max speed in m/s (maps cmd_vel 1.0 -> 0.7 m/s)
        yaw_max: float = 2.0,              # Max yaw rate in rad/s (maps cmd_yaw 1.0 -> 2.0 rad/s)
        tip_threshold_deg: float = 35.0,
        domain_rand: DomainRandomConfig | None = None,
        debug: bool = False,
    ) -> None:
        super().__init__()

        # Resolve MJCF model file
        resolved_path = Path(mjcf_path) if mjcf_path else DEFAULT_XML_PATH
        if not resolved_path.is_file():
            alt = PROJECT_ROOT / "assets" / "mjcf" / "balance_bot.xml"
            if alt.is_file():
                resolved_path = alt
            else:
                raise FileNotFoundError(f"MuJoCo model file not found: {resolved_path}")

        self.mjcf_path = str(resolved_path)
        self.model = mujoco.MjModel.from_xml_path(self.mjcf_path)
        self.data = mujoco.MjData(self.model)

        self.render_mode = render_mode
        self.max_steps = max_steps
        self.tip_threshold_deg = tip_threshold_deg
        self.tip_threshold_rad = math.radians(tip_threshold_deg)
        self.dr = domain_rand
        self._debug = debug

        # Find body & geom IDs
        self._chassis_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, "chassis")
        if self._chassis_id < 0:
            raise ValueError("Body 'chassis' not found in MJCF")

        # Ground geom
        self._ground_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_GEOM, "floor")
        if self._ground_id < 0:
            self._ground_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_GEOM, "ground")

        # Actuators
        self.left_motor_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_ACTUATOR, "left")
        if self.left_motor_id < 0:
            self.left_motor_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_ACTUATOR, "left_motor")

        self.right_motor_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_ACTUATOR, "right")
        if self.right_motor_id < 0:
            self.right_motor_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_ACTUATOR, "right_motor")

        # Wheel joints
        self.left_wheel_joint_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, "left_wheel_joint")
        self.right_wheel_joint_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, "right_wheel_joint")
        self._left_wheel_dof_idx = self.model.jnt_dofadr[self.left_wheel_joint_id]
        self._right_wheel_dof_idx = self.model.jnt_dofadr[self.right_wheel_joint_id]

        # Wheel radius & axle centre
        self._wheel_radius = float(self.model.geom("wheel_left").size[0])
        self._axle = self.model.body("left_wheel_link").pos.copy()
        self._axle[1] = 0.0

        # Nominal dynamics properties for DR
        self._nominal_chassis_mass = float(self.model.body_mass[self._chassis_id])
        self._nominal_chassis_com = self.model.body_ipos[self._chassis_id].copy()
        if self._ground_id >= 0:
            self._nominal_ground_friction = float(self.model.geom_friction[self._ground_id, 0])
        else:
            self._nominal_ground_friction = 1.0
        self._nominal_left_gear = float(self.model.actuator_gear[self.left_motor_id, 0])
        self._nominal_right_gear = float(self.model.actuator_gear[self.right_motor_id, 0])

        # Equilibrium pitch angle (CoM directly above axle)
        self.pitch_eq = self._compute_balance_pitch()

        # Observation Space: Box(6,)
        # [0: pitch, 1: pitch_rate, 2: left_wheel_vel*0.1, 3: right_wheel_vel*0.1, 4: cmd_vel, 5: cmd_yaw]
        obs_low = np.array([-np.pi, -25.0, -10.0, -10.0, -1.0, -1.0], dtype=np.float32)
        obs_high = np.array([np.pi, 25.0, 10.0, 10.0, 1.0, 1.0], dtype=np.float32)
        self.observation_space = spaces.Box(obs_low, obs_high, dtype=np.float32)

        # Action Space: Box(2,) normalized [-1.0, 1.0]
        self.action_space = spaces.Box(
            np.array([-1.0, -1.0], dtype=np.float32),
            np.array([1.0, 1.0], dtype=np.float32),
            dtype=np.float32,
        )

        # Reward parameters
        self.alive_bonus = alive_bonus
        self.pitch_penalty_coef = pitch_penalty_coef
        self.pitch_rate_penalty_coef = pitch_rate_penalty_coef
        self.action_penalty_coef = action_penalty_coef
        self.smoothness_penalty_coef = smoothness_penalty_coef
        self.position_penalty_coef = position_penalty_coef
        self.vel_reward_coef = vel_reward_coef
        self.yaw_reward_coef = yaw_reward_coef
        self.sigma_vel = max(sigma_vel, 1e-6)
        self.sigma_yaw = max(sigma_yaw, 1e-6)
        self.vel_max = vel_max
        self.yaw_max = yaw_max

        # Runtime state
        self._cmd_vel = 0.0
        self._cmd_yaw = 0.0
        self._cmd_zero_pos = np.zeros(2, dtype=np.float32)
        self._was_zero_cmd = True
        self._prev_action = np.zeros(2, dtype=np.float32)
        self._action_delay = 0
        self._action_buffer: list[np.ndarray] = []
        self._step = 0
        self._viewer: mujoco.viewer.Handle | None = None

    def _compute_balance_pitch(self) -> float:
        """Calculate equilibrium pitch angle where CoM sits vertically above axle."""
        com, mass = np.zeros(3), 0.0
        for body in ("chassis", "left_wheel_link", "right_wheel_link"):
            b = self.model.body(body)
            offset = b.pos if body != "chassis" else 0.0
            com += b.mass[0] * (offset + b.ipos)
            mass += b.mass[0]
        dx, _, dz = com / mass - self._axle
        return float(np.arctan2(-dx, dz))

    def _pitch_roll(self) -> tuple[float, float]:
        """Calculates pitch and roll from the MuJoCo IMU quaternion."""
        w, x, y, z = self.data.sensor("imu_quat").data
        pitch = float(np.arcsin(np.clip(2.0 * (w * y - z * x), -1.0, 1.0)))
        roll = float(np.arctan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y)))
        return pitch, roll

    def _get_obs(self) -> np.ndarray:
        """Reads IMU & wheel sensors and returns 6-dim observation."""
        pitch, _ = self._pitch_roll()
        pitch_rate = float(self.data.sensor("imu_gyro").data[1])

        # Wheel rotational velocities scaled by 0.1
        wheel_vel_left = float(self.data.sensor("wheel_left_vel").data[0]) * 0.1
        wheel_vel_right = float(self.data.sensor("wheel_right_vel").data[0]) * 0.1

        obs = np.array(
            [pitch, pitch_rate, wheel_vel_left, wheel_vel_right, self._cmd_vel, self._cmd_yaw],
            dtype=np.float32,
        )

        # Domain Randomization: Add sensor noise
        if self.dr is not None:
            if self.dr.pitch_noise_std_dev > 0.0:
                obs[0] += float(self.np_random.normal(0.0, self.dr.pitch_noise_std_dev))
            if self.dr.pitch_rate_noise_std_dev > 0.0:
                obs[1] += float(self.np_random.normal(0.0, self.dr.pitch_rate_noise_std_dev))
            if self.dr.wheel_vel_noise_std_dev > 0.0:
                obs[2] += float(self.np_random.normal(0.0, self.dr.wheel_vel_noise_std_dev * 0.1))
                obs[3] += float(self.np_random.normal(0.0, self.dr.wheel_vel_noise_std_dev * 0.1))

        return obs

    def reset(
        self,
        seed: int | None = None,
        options: dict[str, Any] | None = None,
    ) -> tuple[np.ndarray, dict[str, Any]]:
        """Reset environment, randomize dynamics, and initialize at equilibrium pose."""
        super().reset(seed=seed)

        mujoco.mj_resetData(self.model, self.data)

        # Domain Randomization: Physical dynamics
        if self.dr is not None:
            if self.dr.mass_scale_range != (1.0, 1.0):
                mass_scale = self.np_random.uniform(*self.dr.mass_scale_range)
                self.model.body_mass[self._chassis_id] = mass_scale * self._nominal_chassis_mass

            if self._ground_id >= 0 and self.dr.friction_scale_range != (1.0, 1.0):
                fric_scale = self.np_random.uniform(*self.dr.friction_scale_range)
                self.model.geom_friction[self._ground_id, 0] = fric_scale * self._nominal_ground_friction

            if self.dr.motor_gain_range != (1.0, 1.0):
                left_gain = self.np_random.uniform(*self.dr.motor_gain_range)
                right_gain = self.np_random.uniform(*self.dr.motor_gain_range)
                self.model.actuator_gear[self.left_motor_id, 0] = left_gain * self._nominal_left_gear
                self.model.actuator_gear[self.right_motor_id, 0] = right_gain * self._nominal_right_gear

            if self.dr.action_delay_steps > 0 and self.dr.action_delay_random:
                self._action_delay = int(self.np_random.integers(0, self.dr.action_delay_steps + 1))
            else:
                self._action_delay = self.dr.action_delay_steps
            self._action_buffer = [np.zeros(2, dtype=np.float32) for _ in range(self._action_delay)]

            # Sample velocity & yaw commands
            if self.np_random.random() < self.dr.cmd_zero_prob:
                self._cmd_vel = 0.0
                self._cmd_yaw = 0.0
            else:
                self._cmd_vel = float(self.np_random.uniform(*self.dr.cmd_vel_range))
                self._cmd_yaw = float(self.np_random.uniform(*self.dr.cmd_yaw_range))
        else:
            self._cmd_vel = 0.0
            self._cmd_yaw = 0.0
            self._action_delay = 0
            self._action_buffer = []

        # Re-compute equilibrium pitch with current chassis mass/com
        self.pitch_eq = self._compute_balance_pitch()

        # Initialize robot at equilibrium lean so wheels rest properly on the ground
        init_pitch = self.pitch_eq + float(self.np_random.uniform(-0.04, 0.04))
        qy = np.array([np.cos(init_pitch / 2.0), 0.0, np.sin(init_pitch / 2.0), 0.0])
        self.data.qpos[3:7] = qy

        rot = np.zeros(9)
        mujoco.mju_quat2Mat(rot, self.data.qpos[3:7])
        self.data.qpos[0:3] = np.array([0.0, 0.0, self._wheel_radius]) - rot.reshape(3, 3) @ self._axle

        # Small initial angular velocity perturbation
        self.data.qvel[4] = float(self.np_random.uniform(-0.15, 0.15))

        self.data.xfrc_applied[self._chassis_id, :] = 0.0
        self.data.qfrc_applied[self._left_wheel_dof_idx] = 0.0
        self.data.qfrc_applied[self._right_wheel_dof_idx] = 0.0

        mujoco.mj_forward(self.model, self.data)

        self._cmd_zero_pos = np.array([self.data.qpos[0], self.data.qpos[1]], dtype=np.float32)
        self._was_zero_cmd = (abs(self._cmd_vel) < 0.05 and abs(self._cmd_yaw) < 0.05)
        self._prev_action = np.zeros(2, dtype=np.float32)
        self._step = 0

        return self._get_obs(), {}

    def step(self, action: np.ndarray) -> tuple[np.ndarray, float, bool, bool, dict[str, Any]]:
        """Advance simulation by 5 sub-steps (100 Hz control), compute reward, return step info."""
        action = np.clip(action, -1.0, 1.0).astype(np.float32)

        # Domain Randomization: Action delay
        if self._action_delay > 0:
            self._action_buffer.append(action.copy())
            action = self._action_buffer.pop(0)

        # Domain Randomization: Motor noise
        if self.dr is not None and self.dr.motor_noise_scale > 0.0:
            noise = self.np_random.uniform(-self.dr.motor_noise_scale, self.dr.motor_noise_scale, size=2)
            action = np.clip(action + noise, -1.0, 1.0).astype(np.float32)

        # Domain Randomization: Random horizontal push impulse
        self.data.xfrc_applied[self._chassis_id, :] = 0.0
        if self.dr is not None and self.dr.push_prob > 0.0:
            if self.np_random.random() < self.dr.push_prob:
                self.data.xfrc_applied[self._chassis_id, 0] = self.np_random.uniform(
                    -self.dr.push_force_max_n, self.dr.push_force_max_n
                )
                self.data.xfrc_applied[self._chassis_id, 1] = self.np_random.uniform(
                    -self.dr.push_force_max_n, self.dr.push_force_max_n
                )

        # Domain Randomization: Resample command mid-episode
        if self.dr is not None and self.dr.cmd_resample_prob > 0.0:
            if self.np_random.random() < self.dr.cmd_resample_prob:
                if self.np_random.random() < self.dr.cmd_zero_prob:
                    self._cmd_vel = 0.0
                    self._cmd_yaw = 0.0
                else:
                    self._cmd_vel = float(self.np_random.uniform(*self.dr.cmd_vel_range))
                    self._cmd_yaw = float(self.np_random.uniform(*self.dr.cmd_yaw_range))

        # Apply motor controls (frame_skip = 5 -> 100 Hz control)
        for _ in range(5):
            self.data.ctrl[self.left_motor_id] = float(action[0])
            self.data.ctrl[self.right_motor_id] = float(action[1])
            mujoco.mj_step(self.model, self.data)

        self._step += 1

        obs = self._get_obs()
        pitch = obs[0]
        pitch_rate = obs[1]
        _, roll = self._pitch_roll()

        # Wheel speeds
        wl = float(self.data.sensor("wheel_left_vel").data[0])
        wr = float(self.data.sensor("wheel_right_vel").data[0])

        # Actual forward velocity (m/s) from wheel rotation & radius
        vel_actual = 0.5 * (wl + wr) * self._wheel_radius

        # Actual yaw rate (rad/s) from IMU gyro Z
        yaw_actual = float(self.data.sensor("imu_gyro").data[2])

        # Target velocities
        vel_target = self._cmd_vel * self.vel_max
        yaw_target = self._cmd_yaw * self.yaw_max

        # Penalties
        pitch_err = pitch - self.pitch_eq
        is_moving = abs(self._cmd_vel) > 0.05 or abs(self._cmd_yaw) > 0.05

        # When moving, allow natural tilt necessary for accelerating forward/backward
        pitch_coef = 1.5 if is_moving else self.pitch_penalty_coef
        pitch_penalty = pitch_coef * (pitch_err**2)
        pitch_rate_penalty = self.pitch_rate_penalty_coef * (pitch_rate**2)
        action_penalty = self.action_penalty_coef * float(np.sum(action**2))
        action_smoothness_penalty = self.smoothness_penalty_coef * float(np.sum((action - self._prev_action)**2))

        # Position hold penalty: active ONLY when commanded to stand still
        if not is_moving:
            if not self._was_zero_cmd:
                # Switched to still: capture position setpoint
                self._cmd_zero_pos = np.array([self.data.qpos[0], self.data.qpos[1]], dtype=np.float32)
                self._was_zero_cmd = True
            dx = float(self.data.qpos[0] - self._cmd_zero_pos[0])
            dy = float(self.data.qpos[1] - self._cmd_zero_pos[1])
            dist = math.sqrt(dx**2 + dy**2)
            position_penalty = self.position_penalty_coef * (dist**2) + (0.5 * self.position_penalty_coef) * dist
        else:
            self._was_zero_cmd = False
            position_penalty = 0.0

        self._prev_action = action.copy()

        # Gaussian tracking rewards
        vel_error = vel_actual - vel_target
        yaw_error = yaw_actual - yaw_target
        vel_tracking_reward = self.vel_reward_coef * math.exp(-(vel_error ** 2) / self.sigma_vel)
        yaw_tracking_reward = self.yaw_reward_coef * math.exp(-(yaw_error ** 2) / self.sigma_yaw)

        reward = (
            self.alive_bonus
            - pitch_penalty
            - pitch_rate_penalty
            - action_penalty
            - action_smoothness_penalty
            - position_penalty
            + vel_tracking_reward
            + yaw_tracking_reward
        )

        # Episode termination
        tipped = (abs(pitch_err) > self.tip_threshold_rad) or (abs(roll) > self.tip_threshold_rad)
        truncated = self._step >= self.max_steps
        terminated = tipped

        if terminated:
            reward -= 10.0

        if self.render_mode == "human":
            self.render()

        info = {
            "pitch_err": pitch_err,
            "pitch": pitch,
            "vel_actual": vel_actual,
            "vel_target": vel_target,
            "yaw_actual": yaw_actual,
            "yaw_target": yaw_target,
            "vel_tracking_reward": vel_tracking_reward,
            "yaw_tracking_reward": yaw_tracking_reward,
        }

        return obs, reward, terminated, truncated, info

    def render(self) -> None:
        """Render to MuJoCo passive viewer."""
        if self.render_mode != "human":
            return
        if self._viewer is None:
            self._viewer = mujoco.viewer.launch_passive(self.model, self.data)
            self._viewer.cam.type = mujoco.mjtCamera.mjCAMERA_FREE
            self._viewer.cam.lookat[:] = [0, 0, 0.06]
            self._viewer.cam.distance = 0.8
            self._viewer.cam.azimuth = 45
            self._viewer.cam.elevation = -25
        self._viewer.sync()

    def close(self) -> None:
        """Close viewer."""
        if self._viewer is not None:
            self._viewer.close()
            self._viewer = None
