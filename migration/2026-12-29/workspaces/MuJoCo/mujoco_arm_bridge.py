"""Relative PICO clutch and MuJoCo-native damped-least-squares Piper IK."""

from __future__ import annotations

import math

import mujoco
import numpy as np
from scipy.spatial.transform import Rotation


CONTROL_HZ = 50.0
POSITION_SCALE = 1.0
ROTATION_SCALE = 1.0
R_HEADSET_WORLD = np.array([
    [0.0, 0.0, -1.0],
    [-1.0, 0.0, 0.0],
    [0.0, 1.0, 0.0],
])
LOCOMOTION_INIT_RAD = np.deg2rad([-1.0, 23.84, -60.0, 0.0, 50.65, -1.5])
# Body-teleop ready pose. Restore the neutral wrist/gripper orientation; don't
# add wrist roll just to improve the CoM score.
MANIPULATION_INIT_RAD = np.deg2rad([0.0, 45.0, -10.0, 0.0, -5.0, 0.0])


class OneEuroFilter:
    """Same 1-Euro filter and tuning as the real PiPER teleoperator."""

    def __init__(self, dim: int, rate: float, min_cutoff: float = 1.0,
                 beta: float = 0.01, d_cutoff: float = 1.0) -> None:
        self.rate = rate
        self.min_cutoff = min_cutoff
        self.beta = beta
        self.d_cutoff = d_cutoff
        self.x_prev: np.ndarray | None = None
        self.dx_prev = np.zeros(dim)

    def _alpha(self, cutoff: float) -> float:
        te = 1.0 / self.rate
        tau = 1.0 / (2.0 * math.pi * cutoff)
        return 1.0 / (1.0 + tau / te)

    def filter(self, value: np.ndarray) -> np.ndarray:
        value = np.asarray(value, dtype=float)
        if self.x_prev is None:
            self.x_prev = value.copy()
            return value.copy()
        derivative_alpha = self._alpha(self.d_cutoff)
        derivative = (value - self.x_prev) * self.rate
        derivative_hat = derivative_alpha * derivative + (1.0 - derivative_alpha) * self.dx_prev
        cutoff = self.min_cutoff + self.beta * np.abs(derivative_hat)
        alpha = np.array([self._alpha(component) for component in cutoff])
        filtered = alpha * value + (1.0 - alpha) * self.x_prev
        self.x_prev = filtered.copy()
        self.dx_prev = derivative_hat.copy()
        return filtered


class MujocoArmBridge:
    def __init__(self, model: mujoco.MjModel) -> None:
        self.model = model
        self.joint_ids = np.array([
            mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, f"piper_joint{i}")
            for i in range(1, 7)
        ])
        self.actuator_ids = np.array([
            mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, f"piper_joint{i}")
            for i in range(1, 7)
        ])
        self.qpos_ids = model.jnt_qposadr[self.joint_ids].astype(int)
        self.dof_ids = model.jnt_dofadr[self.joint_ids].astype(int)
        self.joint_ranges = model.jnt_range[self.joint_ids].copy()
        self.ee_body_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "piper_link6")
        self.arm_base_body_id = mujoco.mj_name2id(
            model, mujoco.mjtObj.mjOBJ_BODY, "piper_base_link"
        )
        self.gripper_actuator_id = mujoco.mj_name2id(
            model, mujoco.mjtObj.mjOBJ_ACTUATOR, "piper_gripper"
        )
        if (
            np.any(self.joint_ids < 0)
            or np.any(self.actuator_ids < 0)
            or self.ee_body_id < 0
            or self.arm_base_body_id < 0
        ):
            raise RuntimeError(
                "combined model is missing Piper joints, actuators, base_link, or link6"
            )
        self.ik_data = mujoco.MjData(model)
        self.active = False
        self.ref_controller_pos: np.ndarray | None = None
        self.ref_controller_rot: Rotation | None = None
        self.ref_ee_pos_base: np.ndarray | None = None
        self.ref_ee_rot_base: Rotation | None = None
        self.pos_filter: OneEuroFilter | None = None
        self.rot_filter: OneEuroFilter | None = None
        self.last_target = LOCOMOTION_INIT_RAD.copy()
        self.last_rejection = ""

    @staticmethod
    def world_pose(controller_pose: np.ndarray) -> tuple[np.ndarray, Rotation]:
        if controller_pose.shape != (7,) or not np.all(np.isfinite(controller_pose)):
            raise ValueError("invalid PICO controller pose")
        pos_world = R_HEADSET_WORLD @ controller_pose[:3]
        controller_rot = Rotation.from_quat(controller_pose[3:7])
        frame_rot = Rotation.from_matrix(R_HEADSET_WORLD)
        rot_world = frame_rot * controller_rot * frame_rot.inv()
        return pos_world, rot_world

    def current_joints(self, data: mujoco.MjData) -> np.ndarray:
        return data.qpos[self.qpos_ids].copy()

    def hold(self, data: mujoco.MjData) -> None:
        self.active = False
        data.ctrl[self.actuator_ids] = self.last_target

    def activate(self, data: mujoco.MjData, controller_pose: np.ndarray) -> None:
        self.ref_controller_pos, self.ref_controller_rot = self.world_pose(controller_pose)
        self.pos_filter = OneEuroFilter(3, CONTROL_HZ)
        self.pos_filter.filter(self.ref_controller_pos)
        self.rot_filter = OneEuroFilter(3, CONTROL_HZ)
        self.rot_filter.filter(self.ref_controller_rot.as_rotvec())
        mujoco.mj_forward(self.model, data)
        base_pos = data.xpos[self.arm_base_body_id].copy()
        base_rot = Rotation.from_matrix(
            data.xmat[self.arm_base_body_id].reshape(3, 3).copy()
        )
        ee_pos_world = data.xpos[self.ee_body_id].copy()
        ee_rot_world = Rotation.from_matrix(
            data.xmat[self.ee_body_id].reshape(3, 3).copy()
        )
        # Clutch references live in the Piper base frame, not MuJoCo world.
        self.ref_ee_pos_base = base_rot.inv().apply(ee_pos_world - base_pos)
        self.ref_ee_rot_base = base_rot.inv() * ee_rot_world
        self.last_target = self.current_joints(data)
        self.active = True

    def _solve(self, data: mujoco.MjData, target_pos: np.ndarray,
               target_rot: Rotation) -> np.ndarray:
        self.ik_data.qpos[:] = data.qpos
        self.ik_data.qvel[:] = 0.0
        self.ik_data.qpos[self.qpos_ids] = self.last_target
        damping = 2e-3
        for _ in range(30):
            mujoco.mj_forward(self.model, self.ik_data)
            current_pos = self.ik_data.xpos[self.ee_body_id]
            current_rot = Rotation.from_matrix(
                self.ik_data.xmat[self.ee_body_id].reshape(3, 3)
            )
            error = np.concatenate([
                target_pos - current_pos,
                (target_rot * current_rot.inv()).as_rotvec(),
            ])
            if np.linalg.norm(error[:3]) < 2e-4 and np.linalg.norm(error[3:]) < 2e-3:
                break
            jacp = np.zeros((3, self.model.nv))
            jacr = np.zeros((3, self.model.nv))
            mujoco.mj_jacBody(self.model, self.ik_data, jacp, jacr, self.ee_body_id)
            jacobian = np.vstack([jacp[:, self.dof_ids], jacr[:, self.dof_ids]])
            dq = jacobian.T @ np.linalg.solve(
                jacobian @ jacobian.T + damping * np.eye(6), error
            )
            max_step = np.max(np.abs(dq))
            if max_step > 0.12:
                dq *= 0.12 / max_step
            self.ik_data.qpos[self.qpos_ids] += dq
        return self.ik_data.qpos[self.qpos_ids].copy()

    def update(self, data: mujoco.MjData, controller_pose: np.ndarray) -> bool:
        if (
            not self.active
            or self.ref_ee_pos_base is None
            or self.ref_ee_rot_base is None
        ):
            return False
        pos, rot = self.world_pose(controller_pose)
        filtered_pos = self.pos_filter.filter(pos)
        filtered_rot = Rotation.from_rotvec(self.rot_filter.filter(rot.as_rotvec()))
        delta_pos = (filtered_pos - self.ref_controller_pos) * POSITION_SCALE
        delta_rot = filtered_rot * self.ref_controller_rot.inv()
        target_pos_base = self.ref_ee_pos_base + delta_pos
        target_rot_base = (
            Rotation.from_rotvec(delta_rot.as_rotvec() * ROTATION_SCALE)
            * self.ref_ee_rot_base
        )
        # Follow the moving/turning As2 by resolving the arm-relative target
        # through the current Piper base pose on every command tick.
        mujoco.mj_forward(self.model, data)
        base_pos = data.xpos[self.arm_base_body_id].copy()
        base_rot = Rotation.from_matrix(
            data.xmat[self.arm_base_body_id].reshape(3, 3).copy()
        )
        target_pos_world = base_pos + base_rot.apply(target_pos_base)
        target_rot_world = base_rot * target_rot_base
        solved = self._solve(data, target_pos_world, target_rot_world)
        if not np.all(np.isfinite(solved)):
            self.last_rejection = "IK returned NaN/Inf"
            return False
        outside = (solved < self.joint_ranges[:, 0]) | (solved > self.joint_ranges[:, 1])
        if np.any(outside):
            names = [f"J{i + 1}" for i in np.flatnonzero(outside)]
            self.last_rejection = f"joint target outside model range: {', '.join(names)}"
            return False
        self.last_target = solved
        data.ctrl[self.actuator_ids] = solved
        self.last_rejection = ""
        return True

    def set_gripper(self, data: mujoco.MjData, trigger: float,
                    reverse: bool = False) -> float:
        trigger = float(np.clip(trigger, 0.0, 1.0))
        if trigger <= 0.05:
            trigger = 0.0
        elif trigger >= 0.95:
            trigger = 1.0
        if reverse:
            trigger = 1.0 - trigger
        joint7_target = 0.035 * (1.0 - trigger)
        data.ctrl[self.gripper_actuator_id] = joint7_target
        return joint7_target
