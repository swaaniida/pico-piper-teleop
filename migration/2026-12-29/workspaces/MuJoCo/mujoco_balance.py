"""Contact-based low-level balance controller for the As2 MuJoCo model.

This is a model-based force controller, not Unitree's learned PPO policy. It
uses the real simulated mass/inertia, body state, foot contacts and leg Jacobians
to turn a desired base wrench into joint torques.
"""

from __future__ import annotations

import mujoco
import numpy as np


LEGS = ("FL", "FR", "RL", "RR")
# With the model's home leg angles and full Piper payload, the supported
# standing equilibrium settles near this height. Keep it fixed from startup;
# sampling after the arm transition would bless any startup collapse as target.
STANDING_BASE_HEIGHT_M = 0.31


class As2BalanceController:
    def __init__(self, model: mujoco.MjModel, data: mujoco.MjData,
                 nominal_height: float | None = None) -> None:
        self.model = model
        self.base_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "base_link")
        self.floor_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "floor")
        free_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "floating_base_joint")
        self.base_dof = int(model.jnt_dofadr[free_id])
        self.mass = float(model.body_subtreemass[self.base_id])
        self.nominal_height = float(data.qpos[2] if nominal_height is None else nominal_height)
        self.foot_geoms: list[int] = []
        self.foot_bodies: list[int] = []
        self.leg_dofs: list[np.ndarray] = []
        for leg in LEGS:
            body_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, f"{leg}_calf")
            geom_id = next(
                i for i in range(model.ngeom)
                if model.geom_bodyid[i] == body_id
                and model.geom_type[i] == mujoco.mjtGeom.mjGEOM_SPHERE
                and abs(float(model.geom_size[i, 0]) - 0.028) < 1e-6
            )
            joints = [mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT,
                                        f"{leg}_{part}_joint")
                      for part in ("hip", "thigh", "calf")]
            self.foot_geoms.append(geom_id)
            self.foot_bodies.append(body_id)
            self.leg_dofs.append(model.jnt_dofadr[joints].astype(int))

    def _stance_feet(self, data: mujoco.MjData) -> list[int]:
        touching: set[int] = set()
        for i in range(data.ncon):
            contact = data.contact[i]
            if contact.geom1 == self.floor_id:
                foot = contact.geom2
            elif contact.geom2 == self.floor_id:
                foot = contact.geom1
            else:
                continue
            if foot in self.foot_geoms:
                touching.add(self.foot_geoms.index(foot))
        return sorted(touching)

    def torques(self, data: mujoco.MjData, desired_linear: float,
                desired_yaw_rate: float, desired_pitch: float = 0.0,
                desired_roll: float = 0.0) -> np.ndarray:
        """Return stance-leg torques; swing control remains in the gait PD."""
        result = np.zeros(12)
        stance = self._stance_feet(data)
        if not stance:
            return result

        rotation = data.xmat[self.base_id].reshape(3, 3)
        # RPY values are in the As2 body convention (+X forward, +Y left).
        roll = float(np.arctan2(rotation[2, 1], rotation[2, 2]))
        pitch = float(np.arctan2(-rotation[2, 0],
                                 np.hypot(rotation[0, 0], rotation[1, 0])))
        base_vel = data.qvel[self.base_dof:self.base_dof + 6]
        linear_world = base_vel[:3]
        linear_body = rotation.T @ linear_world
        angular_world = base_vel[3:6]
        angular_body = rotation.T @ angular_world

        target_velocity_body = np.array([desired_linear, 0.0, 0.0])
        accel_body = np.array([3.5, 2.0, 0.0]) * (target_velocity_body - linear_body)
        force_world = self.mass * (rotation @ accel_body)
        force_world[2] += self.mass * 9.81 + 450.0 * (self.nominal_height - data.qpos[2]) - 55.0 * linear_world[2]

        # Stick lean is a desired body attitude; angular damping remains active
        # even when sticks are released, so the robot returns to level.
        target_rpy = np.array([desired_roll, desired_pitch, 0.0])
        attitude = np.array([roll, pitch, 0.0])
        omega_target = np.array([0.0, 0.0, desired_yaw_rate])
        torque_body = np.array([95.0, 110.0, 0.0]) * (target_rpy - attitude)
        torque_body += np.array([14.0, 16.0, 4.0]) * (omega_target - angular_body)
        torque_world = rotation @ torque_body
        com = data.subtree_com[self.base_id].copy()

        # Solve the contact-force distribution for the requested net wrench.
        matrix = np.zeros((6, 3 * len(stance)))
        foot_positions: list[np.ndarray] = []
        for column, leg_index in enumerate(stance):
            pos = data.geom_xpos[self.foot_geoms[leg_index]].copy()
            foot_positions.append(pos)
            arm = pos - com
            skew = np.array([[0.0, -arm[2], arm[1]],
                             [arm[2], 0.0, -arm[0]],
                             [-arm[1], arm[0], 0.0]])
            matrix[:3, 3 * column:3 * column + 3] = np.eye(3)
            matrix[3:, 3 * column:3 * column + 3] = skew
        wrench = np.r_[force_world, torque_world]
        forces = np.linalg.lstsq(matrix, wrench, rcond=1e-4)[0].reshape(-1, 3)
        # Approximate Coulomb friction cone and prevent the ground pulling feet.
        for force in forces:
            force[2] = max(0.0, force[2])
            horizontal = float(np.linalg.norm(force[:2]))
            limit = 0.65 * force[2]
            if horizontal > limit and horizontal > 1e-9:
                force[:2] *= limit / horizontal

        jacp = np.zeros((3, self.model.nv))
        jacr = np.zeros((3, self.model.nv))
        for local, leg_index in enumerate(stance):
            mujoco.mj_jac(self.model, data, jacp, jacr,
                          foot_positions[local], self.foot_bodies[leg_index])
            # ``forces`` is ground-on-robot contact force. The motors must
            # apply the opposite generalized effort through the leg to create
            # that reaction at a planted foot.
            generalized = -(jacp.T @ forces[local])
            dofs = self.leg_dofs[leg_index]
            # Each As2 leg motor is a direct joint torque actuator.
            result[np.arange(leg_index * 3, leg_index * 3 + 3)] += generalized[dofs]
        return result
