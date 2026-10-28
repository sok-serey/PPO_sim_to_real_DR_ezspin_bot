"""Gymnasium environment for a two-wheel self-balancing robot in MuJoCo."""

from pathlib import Path

import mujoco
import numpy as np
from gymnasium import spaces
from gymnasium.envs.mujoco import MujocoEnv

MODEL_PATH = Path(__file__).parent / "assets" / "balance_bot.xml"

DEFAULT_CAMERA_CONFIG = {
    "trackbodyid": 1,
    "distance": 1.2,
    "elevation": -15.0,
    "azimuth": 90.0,
}


class BalanceBotEnv(MujocoEnv):
    """Keep the robot balanced and (optionally) track a forward velocity command.

    The CAD centre of mass is behind the wheel axle, so the robot balances at a
    lean (``pitch_eq``, ~0.31 rad) rather than at pitch = 0. Observations report
    the raw IMU pitch, like the real sensor; reward and termination use the
    error from the balance angle.

    Observation (10):
        pitch, roll, pitch_rate, roll_rate, yaw_rate,
        left_wheel_vel, right_wheel_vel,
        cmd_forward_vel, prev_action_left, prev_action_right
    Action (2): normalized wheel torques in [-1, 1].
    """

    metadata = {"render_modes": ["human", "rgb_array", "depth_array"]}

    def __init__(
        self,
        frame_skip: int = 5,  # 0.002 s * 5 = 100 Hz control
        max_init_pitch: float = 0.15,  # around the balance angle
        fall_angle: float = 0.6,  # from the balance angle
        command_vel: bool = False,
        obs_noise: float = 0.01,
        randomize_dynamics: bool = True,
        render_mode: str | None = None,
        **kwargs,
    ):
        self.max_init_pitch = max_init_pitch
        self.fall_angle = fall_angle
        self.command_vel = command_vel
        self.obs_noise = obs_noise
        self.randomize_dynamics = randomize_dynamics
        self.cmd_vel = 0.0
        self.prev_action = np.zeros(2)

        observation_space = spaces.Box(-np.inf, np.inf, shape=(10,), dtype=np.float64)
        super().__init__(
            str(MODEL_PATH),
            frame_skip,
            observation_space=observation_space,
            render_mode=render_mode,
            default_camera_config=DEFAULT_CAMERA_CONFIG,
            **kwargs,
        )
        self.metadata["render_fps"] = int(np.round(1.0 / self.dt))

        self._nominal_mass = self.model.body_mass.copy()
        self._nominal_friction = self.model.geom_friction.copy()
        self._chassis_id = self.model.body("chassis").id
        self._nominal_chassis_com = self.model.body_ipos[self._chassis_id].copy()
        self._wheel_radius = float(self.model.geom("wheel_left").size[0])
        # Axle centre in the chassis frame (wheels share x/z, differ in y).
        self._axle = self.model.body("left_wheel_link").pos.copy()
        self._axle[1] = 0.0
        self.pitch_eq = self._balance_pitch()

    # ------------------------------------------------------------------ helpers
    def _sensor(self, name: str) -> np.ndarray:
        return self.data.sensor(name).data

    def _pitch_roll(self) -> tuple[float, float]:
        w, x, y, z = self._sensor("imu_quat")
        pitch = np.arcsin(np.clip(2.0 * (w * y - z * x), -1.0, 1.0))
        roll = np.arctan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y))
        return float(pitch), float(roll)

    def _balance_pitch(self) -> float:
        """Pitch at which the whole-robot centre of mass is directly above the axle."""
        com, mass = np.zeros(3), 0.0
        for body in ("chassis", "left_wheel_link", "right_wheel_link"):
            b = self.model.body(body)
            offset = b.pos if body != "chassis" else 0.0
            com += b.mass[0] * (offset + b.ipos)
            mass += b.mass[0]
        dx, _, dz = com / mass - self._axle
        return float(np.arctan2(-dx, dz))

    def _forward_vel(self) -> float:
        # Average wheel speed * radius, i.e. what wheel encoders would report.
        wl, wr = self._sensor("wheel_left_vel")[0], self._sensor("wheel_right_vel")[0]
        return 0.5 * (wl + wr) * self._wheel_radius

    def _get_obs(self) -> np.ndarray:
        pitch, roll = self._pitch_roll()
        gyro = self._sensor("imu_gyro")  # in IMU frame: x=roll, y=pitch, z=yaw rates
        obs = np.array(
            [
                pitch,
                roll,
                gyro[1],
                gyro[0],
                gyro[2],
                self._sensor("wheel_left_vel")[0] * 0.1,
                self._sensor("wheel_right_vel")[0] * 0.1,
                self.cmd_vel,
                *self.prev_action,
            ]
        )
        if self.obs_noise > 0:
            obs[:7] += self.np_random.normal(0.0, self.obs_noise, size=7)
        return obs

    # --------------------------------------------------------------------- gym
    def step(self, action):
        action = np.clip(action, -1.0, 1.0)
        self.do_simulation(action, self.frame_skip)

        pitch, roll = self._pitch_roll()
        gyro = self._sensor("imu_gyro")
        fwd_vel = self._forward_vel()

        pitch_err = pitch - self.pitch_eq
        upright = np.cos(pitch_err)
        vel_err = fwd_vel - self.cmd_vel
        reward = (
            1.0 * upright
            - 0.5 * pitch_err**2
            - 0.02 * gyro[1] ** 2
            - 0.5 * vel_err**2
            - 0.05 * gyro[2] ** 2
            - 0.01 * float(np.sum(action**2))
            - 0.05 * float(np.sum((action - self.prev_action) ** 2))
        )
        self.prev_action = action.copy()

        terminated = bool(abs(pitch_err) > self.fall_angle or abs(roll) > self.fall_angle)
        if terminated:
            reward -= 10.0

        if self.render_mode == "human":
            self.render()

        info = {"pitch": pitch, "pitch_eq": self.pitch_eq, "forward_vel": fwd_vel, "cmd_vel": self.cmd_vel}
        return self._get_obs(), reward, terminated, False, info

    def reset_model(self) -> np.ndarray:
        if self.randomize_dynamics:
            self.model.body_mass[:] = self._nominal_mass * self.np_random.uniform(0.8, 1.2, size=self._nominal_mass.shape)
            self.model.geom_friction[:, 0] = self._nominal_friction[:, 0] * self.np_random.uniform(0.7, 1.3)
            # CAD centre of mass is never exact: shift it by up to 5 mm in x/z.
            com = self._nominal_chassis_com.copy()
            com[[0, 2]] += self.np_random.uniform(-0.005, 0.005, size=2)
            self.model.body_ipos[self._chassis_id] = com
        self.pitch_eq = self._balance_pitch()

        qpos = self.init_qpos.copy()
        qvel = self.init_qvel.copy()

        # Random initial lean about the wheel axle (y axis) and random heading.
        pitch = self.pitch_eq + self.np_random.uniform(-self.max_init_pitch, self.max_init_pitch)
        yaw = self.np_random.uniform(-np.pi, np.pi)
        qy = np.array([np.cos(pitch / 2), 0.0, np.sin(pitch / 2), 0.0])
        qz = np.array([np.cos(yaw / 2), 0.0, 0.0, np.sin(yaw / 2)])
        qpos[3:7] = _quat_mul(qz, qy)
        # Rotate about the axle so the wheels stay on the floor.
        rot = np.zeros(9)
        mujoco.mju_quat2Mat(rot, qpos[3:7])
        qpos[0:3] = np.array([0.0, 0.0, self._wheel_radius]) - rot.reshape(3, 3) @ self._axle
        qvel[3:6] = self.np_random.normal(0.0, 0.1, size=3)  # small angular kick

        self.set_state(qpos, qvel)

        self.cmd_vel = self.np_random.uniform(-0.5, 0.5) if self.command_vel else 0.0
        self.prev_action = np.zeros(2)
        return self._get_obs()


def _quat_mul(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    w1, x1, y1, z1 = a
    w2, x2, y2, z2 = b
    return np.array(
        [
            w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
            w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
            w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
            w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
        ]
    )
