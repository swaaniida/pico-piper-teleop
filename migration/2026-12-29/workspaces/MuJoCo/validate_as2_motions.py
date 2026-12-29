#!/usr/bin/env python3
"""Visual motion sweep for the As2 + Piper model; never connects to PICO."""

from __future__ import annotations

import argparse
from pathlib import Path
import time

import mujoco
import mujoco.viewer
import numpy as np

from mujoco_balance import As2BalanceController, STANDING_BASE_HEIGHT_M
from mujoco_base_bridge import DynamicPostureBridge, KinematicBaseBridge, TrotGaitBridge
from pico_mujoco_teleop import configure_pose, leg_pd


ROOT = Path(__file__).resolve().parent
MOTIONS = (
    ("forward", 0.30, 0.00, 0.00, 0.00),
    ("reverse", -0.30, 0.00, 0.00, 0.00),
    ("yaw_left", 0.00, 0.60, 0.00, 0.00),
    ("yaw_right", 0.00, -0.60, 0.00, 0.00),
    ("forward_left", 0.22, 0.42, 0.00, 0.00),
    ("forward_right", 0.22, -0.42, 0.00, 0.00),
    ("pitch_down", 0.00, 0.00, np.deg2rad(7.0), 0.00),
    ("pitch_up", 0.00, 0.00, -np.deg2rad(7.0), 0.00),
    ("roll_left", 0.00, 0.00, 0.00, np.deg2rad(7.0)),
    ("roll_right", 0.00, 0.00, 0.00, -np.deg2rad(7.0)),
)


def body_rpy(data: mujoco.MjData, body_id: int) -> tuple[float, float]:
    rotation = data.xmat[body_id].reshape(3, 3)
    roll = np.arctan2(rotation[2, 1], rotation[2, 2])
    pitch = np.arctan2(-rotation[2, 0], np.hypot(rotation[0, 0], rotation[1, 0]))
    return float(np.rad2deg(roll)), float(np.rad2deg(pitch))


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--model", type=Path, default=ROOT / "models/as2_piper.xml")
    parser.add_argument("--duration", type=float, default=1.5,
                        help="seconds per motion (default: 1.5)")
    parser.add_argument("--headless", action="store_true",
                        help="run without opening a MuJoCo viewer")
    args = parser.parse_args()

    model = mujoco.MjModel.from_xml_path(str(args.model.resolve()))
    data = mujoco.MjData(model)
    key = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_KEY, "home")
    mujoco.mj_resetDataKeyframe(model, data, key)
    leg_ids = configure_pose(model, data, False, False)
    nominal = data.qpos[leg_ids[0]].copy()
    joint_ids = [
        mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, f"{leg}_{part}_joint")
        for leg in ("FL", "FR", "RL", "RR")
        for part in ("hip", "thigh", "calf")
    ]
    ranges = model.jnt_range[joint_ids]
    balance = As2BalanceController(model, data, STANDING_BASE_HEIGHT_M)
    base = KinematicBaseBridge(model)
    gait = TrotGaitBridge()
    posture = DynamicPostureBridge()
    steps_per_motion = max(1, round(args.duration / model.opt.timestep))

    viewer_context = None
    viewer = None
    if not args.headless:
        viewer_context = mujoco.viewer.launch_passive(model, data)
        viewer = viewer_context.__enter__()
        viewer.cam.distance = 2.2
        viewer.cam.azimuth = 135
        viewer.cam.elevation = -18
        viewer.sync()

    def step(linear: float, angular: float, pitch: float, roll: float) -> None:
        base.linear_target = linear
        base.angular_target = angular
        base.pitch_target = pitch
        base.roll_target = roll
        base.update_body_commands(model.opt.timestep)
        pose_target = posture.target(nominal, pitch, roll, model.opt.timestep)
        target = gait.target(pose_target, base.linear, base.angular, model.opt.timestep)
        target = np.clip(target, ranges[:, 0], ranges[:, 1])
        balance_torque = balance.torques(
            data, base.linear, base.angular, pitch, roll
        )
        leg_pd(model, data, target, *leg_ids, balance_torque=balance_torque)
        mujoco.mj_step(model, data)
        if viewer is not None and data.time >= next_sync[0]:
            viewer.sync()
            next_sync[0] += 0.02
            expected = wall_start[0] + data.time - sim_start[0]
            delay = expected - time.monotonic()
            if delay > 0:
                time.sleep(delay)

    try:
        sim_start = [data.time]
        wall_start = [time.monotonic()]
        next_sync = [data.time]
        print("Settling with As2 contact balance…", flush=True)
        for _ in range(round(1.0 / model.opt.timestep)):
            if viewer is not None and not viewer.is_running():
                return 0
            step(0.0, 0.0, 0.0, 0.0)

        print("motion         dx[m]   dy[m]   z[m]  roll° pitch° contacts sat%")
        for name, linear, angular, pitch, roll in MOTIONS:
            if viewer is not None and not viewer.is_running():
                break
            print(f"Now playing: {name}", flush=True)
            start = data.qpos[:3].copy()
            rotation = data.xmat[balance.base_id].reshape(3, 3).copy()
            for _ in range(steps_per_motion):
                if viewer is not None and not viewer.is_running():
                    break
                step(linear, angular, pitch, roll)
                if not np.all(np.isfinite(data.qpos)):
                    print(f"FAIL: non-finite state during {name}")
                    return 1
                if data.qpos[2] < 0.16:
                    print(f"FAIL: base fell below 0.16 m during {name}")
                    return 1
            delta = data.qpos[:3] - start
            displacement = rotation.T @ delta
            roll_deg, pitch_deg = body_rpy(data, balance.base_id)
            contacts = len(balance._stance_feet(data))
            ctrl = data.ctrl[leg_ids[2]]
            limits = model.actuator_ctrlrange[leg_ids[2]]
            saturation = 100.0 * np.mean(
                (ctrl <= limits[:, 0] + 1e-3) | (ctrl >= limits[:, 1] - 1e-3)
            )
            print(f"{name:14s} {displacement[0]:+6.3f} {displacement[1]:+6.3f} "
                  f"{data.qpos[2]:5.3f} {roll_deg:+6.1f} {pitch_deg:+6.1f} "
                  f"{contacts:>3d} {saturation:4.0f}")

        if viewer is not None and viewer.is_running():
            print("Sweep complete; close the MuJoCo window to exit.", flush=True)
            while viewer.is_running():
                viewer.sync()
                time.sleep(0.05)
        else:
            print("Sweep complete (headless MuJoCo only; no PICO/robot commands).")
        return 0
    finally:
        if viewer_context is not None:
            viewer_context.__exit__(None, None, None)


if __name__ == "__main__":
    raise SystemExit(main())
