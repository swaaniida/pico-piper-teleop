#!/usr/bin/env python3
"""Open the combined robot and hold the As2 in its initial standing pose."""

from __future__ import annotations

import argparse
from pathlib import Path
import time

import mujoco
import mujoco.viewer
import numpy as np


ROOT = Path(__file__).resolve().parent


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--model", type=Path, default=ROOT / "models/as2_piper.xml")
    parser.add_argument("--no-leg-hold", action="store_true")
    pose_group = parser.add_mutually_exclusive_group()
    pose_group.add_argument(
        "--sit",
        action="store_true",
        help="start in a stable low crouch for floor-level manipulation",
    )
    pose_group.add_argument(
        "--forward-floor",
        action="store_true",
        help="stand with a natural forward tilt and place the gripper at the floor",
    )
    args = parser.parse_args()

    model = mujoco.MjModel.from_xml_path(str(args.model.resolve()))
    data = mujoco.MjData(model)
    home = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_KEY, "home")
    mujoco.mj_resetDataKeyframe(model, data, home)

    leg_joint_names = [
        f"{corner}_{joint}_joint"
        for corner in ("FL", "FR", "RL", "RR")
        for joint in ("hip", "thigh", "calf")
    ]
    qpos_ids = np.array([model.jnt_qposadr[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, n)] for n in leg_joint_names])
    dof_ids = np.array([model.jnt_dofadr[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, n)] for n in leg_joint_names])
    actuator_ids = np.array([mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, n.removesuffix("_joint")) for n in leg_joint_names])
    if args.sit:
        # Symmetric low crouch validated in simulation: the base settles near
        # 0.10 m with all four feet in contact and negligible body tilt.
        data.qpos[2] = 0.12
        data.qpos[qpos_ids] = np.tile([0.0, 1.40, -2.60], 4)
        mujoco.mj_forward(model, data)
    elif args.forward_floor:
        # The front legs crouch farther than the rear legs, producing a stable
        # four-foot stance. Starting at its equilibrium avoids an artificial drop.
        tilt = np.deg2rad(21.0)
        data.qpos[2] = 0.205
        data.qpos[3:7] = [np.cos(tilt / 2), 0.0, np.sin(tilt / 2), 0.0]
        data.qpos[qpos_ids] = np.array(
            [0.0, 1.30, -2.45] * 2 + [0.0, 0.85, -1.70] * 2
        )

        # Downward reach checked together with the tilted-base pose: the gripper
        # pads meet the floor while the wrist remains neutral.
        arm_target = np.deg2rad([0.0, 145.96, -102.42, 0.0, 45.43, 0.0])
        arm_joint_ids = np.array([
            model.jnt_qposadr[mujoco.mj_name2id(
                model, mujoco.mjtObj.mjOBJ_JOINT, f"piper_joint{i}"
            )]
            for i in range(1, 7)
        ])
        arm_actuator_ids = np.array([
            mujoco.mj_name2id(
                model, mujoco.mjtObj.mjOBJ_ACTUATOR, f"piper_joint{i}"
            )
            for i in range(1, 7)
        ])
        data.qpos[arm_joint_ids] = arm_target
        data.ctrl[arm_actuator_ids] = arm_target
        mujoco.mj_forward(model, data)
    target = data.qpos[qpos_ids].copy()
    kp = np.tile([45.0, 55.0, 55.0], 4)
    kd = np.tile([2.0, 2.5, 2.5], 4)

    with mujoco.viewer.launch_passive(model, data) as viewer:
        viewer.cam.distance = 2.2
        viewer.cam.azimuth = 155 if args.forward_floor else 135
        viewer.cam.elevation = -12 if args.forward_floor else -18
        while viewer.is_running():
            step_start = time.time()
            if not args.no_leg_hold:
                torque = kp * (target - data.qpos[qpos_ids]) - kd * data.qvel[dof_ids]
                limits = model.actuator_ctrlrange[actuator_ids]
                data.ctrl[actuator_ids] = np.clip(torque, limits[:, 0], limits[:, 1])
            mujoco.mj_step(model, data)
            viewer.sync()
            remaining = model.opt.timestep - (time.time() - step_start)
            if remaining > 0:
                time.sleep(remaining)


if __name__ == "__main__":
    main()
