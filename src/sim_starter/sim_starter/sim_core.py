"""ROS-free simulation core.

Everything physics-related lives here so it can be unit-tested with plain
pytest, without a ROS graph. The ROS node in ``sim_node.py`` is a thin
wrapper around :class:`DiffDriveSim`.
"""

from __future__ import annotations

from dataclasses import dataclass
import math

import mujoco
import numpy as np

WORLD_GROUP = 0
ROBOT_GROUP = 1


@dataclass
class Pose2D:
    x: float
    y: float
    yaw: float


@dataclass
class ScanConfig:
    num_rays: int = 180
    angle_min: float = -math.pi
    angle_max: float = math.pi
    range_min: float = 0.12
    range_max: float = 8.0
    noise_std: float = 0.01

    @property
    def angle_increment(self) -> float:
        # Full circle: the last ray must not duplicate the first one.
        span = self.angle_max - self.angle_min
        return span / self.num_rays

    def angles(self) -> np.ndarray:
        return self.angle_min + self.angle_increment * np.arange(self.num_rays)


class DiffDriveSim:
    """A differential-drive robot simulated with MuJoCo."""

    def __init__(
        self,
        model_path: str,
        wheel_radius: float = 0.05,
        wheel_separation: float = 0.30,
        scan: ScanConfig | None = None,
        seed: int = 0,
    ) -> None:
        self.model = mujoco.MjModel.from_xml_path(model_path)
        self.data = mujoco.MjData(self.model)
        self.wheel_radius = wheel_radius
        self.wheel_separation = wheel_separation
        self.scan_config = scan or ScanConfig()
        self.rng = np.random.default_rng(seed)

        m = self.model
        self._base_body = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, 'base_link')
        self._lidar_site = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_SITE, 'lidar')
        self._root_qpos = m.jnt_qposadr[
            mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, 'root')]
        self._root_qvel = m.jnt_dofadr[
            mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, 'root')]
        self.wheel_joints = ('left_wheel_joint', 'right_wheel_joint')
        self._wheel_qpos = []
        self._wheel_qvel = []
        for name in self.wheel_joints:
            jid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, name)
            self._wheel_qpos.append(m.jnt_qposadr[jid])
            self._wheel_qvel.append(m.jnt_dofadr[jid])
        self._left_act = mujoco.mj_name2id(
            m, mujoco.mjtObj.mjOBJ_ACTUATOR, 'left_wheel_motor')
        self._right_act = mujoco.mj_name2id(
            m, mujoco.mjtObj.mjOBJ_ACTUATOR, 'right_wheel_motor')

        # Bodies that belong to the robot (base_link and all its descendants).
        robot_bodies = {self._base_body}
        for b in range(m.nbody):
            parent = m.body_parentid[b]
            if parent in robot_bodies and b != 0:
                robot_bodies.add(b)
        self._robot_bodies = robot_bodies
        self._floor_geom = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, 'floor')

        # Lidar sees only world geoms.
        self._lidar_groups = np.zeros(6, dtype=np.uint8)
        self._lidar_groups[WORLD_GROUP] = 1

        mujoco.mj_forward(self.model, self.data)

    # ------------------------------------------------------------------ time
    @property
    def timestep(self) -> float:
        return float(self.model.opt.timestep)

    @property
    def time(self) -> float:
        return float(self.data.time)

    def step(self, n: int = 1) -> None:
        mujoco.mj_step(self.model, self.data, nstep=max(1, int(n)))

    # --------------------------------------------------------------- control
    def set_cmd_vel(self, linear: float, angular: float) -> None:
        """Convert a body twist into wheel angular velocity targets."""
        half = self.wheel_separation / 2.0
        left = (linear - angular * half) / self.wheel_radius
        right = (linear + angular * half) / self.wheel_radius
        self.data.ctrl[self._left_act] = left
        self.data.ctrl[self._right_act] = right

    # ------------------------------------------------------------- sensing
    def pose(self) -> Pose2D:
        q = self.data.qpos
        a = self._root_qpos
        x, y = float(q[a]), float(q[a + 1])
        w, qx, qy, qz = q[a + 3:a + 7]
        yaw = math.atan2(2.0 * (w * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))
        return Pose2D(x, y, yaw)

    def pose3d(self) -> tuple[np.ndarray, np.ndarray]:
        """Position (x, y, z) and quaternion (w, x, y, z) of base_link."""
        a = self._root_qpos
        return self.data.qpos[a:a + 3].copy(), self.data.qpos[a + 3:a + 7].copy()

    def body_twist(self) -> tuple[np.ndarray, np.ndarray]:
        """Linear and angular velocity of base_link, in the base_link frame."""
        v = self.data.qvel
        a = self._root_qvel
        lin_world = v[a:a + 3]
        ang_local = v[a + 3:a + 6]  # free-joint angular velocity is body-local
        rot = self.data.xmat[self._base_body].reshape(3, 3)
        return rot.T @ lin_world, ang_local.copy()

    def wheel_states(self) -> tuple[list[float], list[float]]:
        pos = [float(self.data.qpos[i]) for i in self._wheel_qpos]
        vel = [float(self.data.qvel[i]) for i in self._wheel_qvel]
        return pos, vel

    def scan(self) -> np.ndarray:
        """Return simulated 2-D lidar ranges; ``inf`` means no return."""
        cfg = self.scan_config
        origin = self.data.site_xpos[self._lidar_site].copy()
        yaw = self.pose().yaw
        angles = yaw + cfg.angles()
        vec = np.zeros((cfg.num_rays, 3))
        vec[:, 0] = np.cos(angles)
        vec[:, 1] = np.sin(angles)
        geomid = np.full(cfg.num_rays, -1, dtype=np.int32)
        dist = np.full(cfg.num_rays, -1.0)
        mujoco.mj_multiRay(
            self.model, self.data, origin, vec.ravel(), self._lidar_groups,
            1, -1, geomid, dist, None, cfg.num_rays, cfg.range_max)
        ranges = dist.copy()
        hit = (ranges >= 0.0)
        if cfg.noise_std > 0.0:
            ranges[hit] += self.rng.normal(0.0, cfg.noise_std, int(hit.sum()))
        ranges[~hit] = np.inf
        ranges[hit & (ranges > cfg.range_max)] = np.inf
        ranges[hit & (ranges < cfg.range_min)] = cfg.range_min
        return ranges

    def in_collision(self) -> bool:
        """Return True if a robot geom touches any world geom except the floor."""
        m, d = self.model, self.data
        for i in range(d.ncon):
            c = d.contact[i]
            g1, g2 = int(c.geom1), int(c.geom2)
            b1, b2 = m.geom_bodyid[g1], m.geom_bodyid[g2]
            r1, r2 = b1 in self._robot_bodies, b2 in self._robot_bodies
            if r1 == r2:
                continue
            other = g2 if r1 else g1
            if other != self._floor_geom:
                return True
        return False
