#!/usr/bin/env python3
"""Replay PICO-shaped controller samples through the real MuJoCo command path."""

from __future__ import annotations

import argparse
from pathlib import Path
import signal
import time

# Reuse the teleoperation model setup and actuator helpers.
from pico_mujoco_teleop import (
    INIT_DURATION_S,
    configure_pose,
    interpolate_arm,
    leg_pd,
)

import mujoco
import mujoco.viewer
import numpy as np

from mujoco_arm_bridge import MujocoArmBridge
from mujoco_arm_bridge import MANIPULATION_INIT_RAD
from mujoco_balance import As2BalanceController, STANDING_BASE_HEIGHT_M
from mujoco_base_bridge import DynamicPostureBridge, KinematicBaseBridge, TrotGaitBridge
from pico_input import PicoSample


ROOT = Path(__file__).resolve().parent
COMMAND_DT = 0.02
RENDER_DT = 0.05
SCRIPT = (
    # name, duration, right stick [x,y], left stick [x,y], left grip, B, stale
    ("idle", 0.8, (0.0, 0.0), (0.0, 0.0), 0.0, False, False),
    ("forward", 1.5, (0.0, 0.85), (0.0, 0.0), 1.0, False, False),
    ("reverse", 1.5, (0.0, -0.85), (0.0, 0.0), 1.0, False, False),
    ("yaw_left", 1.2, (-0.85, 0.0), (0.0, 0.0), 1.0, False, False),
    ("yaw_right", 1.2, (0.85, 0.0), (0.0, 0.0), 1.0, False, False),
    ("diagonal_left", 1.5, (-0.55, 0.65), (0.0, 0.0), 1.0, False, False),
    ("diagonal_right", 1.5, (0.55, 0.65), (0.0, 0.0), 1.0, False, False),
    ("pitch_down", 1.0, (0.0, 0.0), (0.0, 0.75), 1.0, False, False),
    ("pitch_up", 1.0, (0.0, 0.0), (0.0, -0.75), 1.0, False, False),
    ("roll_left", 1.0, (0.0, 0.0), (-0.75, 0.0), 1.0, False, False),
    ("roll_right", 1.0, (0.0, 0.0), (0.75, 0.0), 1.0, False, False),
    ("B_stop", 0.7, (0.0, 0.9), (0.0, 0.0), 1.0, True, False),
    ("stale_stop", 0.7, (0.0, 0.9), (0.0, 0.0), 1.0, False, True),
)


class ScriptedPicoInput:
    """Deterministic PicoSample stream; no XR service or controller required."""

    def __init__(self) -> None:
        self.started = time.monotonic()
        self.sequence = 0
        self.segment = "idle"

    def read(self) -> PicoSample:
        elapsed = time.monotonic() - self.started
        self.sequence += 1
        for name, duration, right, left, grip, b_button, stale in SCRIPT:
            if elapsed < duration:
                self.segment = name
                break
            elapsed -= duration
        else:
            self.segment = "complete"
            right, left, grip, b_button, stale = (0.0, 0.0), (0.0, 0.0), 0.0, False, False
        return PicoSample(
            timestamp_ns=self.sequence * 20_000_000,
            received_monotonic=time.monotonic(),
            right_pose=np.array([0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0]),
            right_grip=0.0,
            right_trigger=0.0,
            right_axis=np.asarray(right, dtype=float),
            left_axis=np.asarray(left, dtype=float),
            left_grip=float(grip),
            a_button=False,
            b_button=bool(b_button),
            stale=bool(stale),
        )


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--model", type=Path, default=ROOT / "models/as2_piper.xml")
    parser.add_argument("--duration", type=float, default=None,
                        help="stop after this many seconds; default runs until viewer closes")
    parser.add_argument("--headless", action="store_true",
                        help="run scripted inputs without a viewer")
    args = parser.parse_args()

    model = mujoco.MjModel.from_xml_path(str(args.model.resolve()))
    data = mujoco.MjData(model)
    home = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_KEY, "home")
    mujoco.mj_resetDataKeyframe(model, data, home)
    leg_ids = configure_pose(model, data, False, False)
    nominal = data.qpos[leg_ids[0]].copy()
    leg_joint_ids = [
        mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, f"{leg}_{part}_joint")
        for leg in ("FL", "FR", "RL", "RR")
        for part in ("hip", "thigh", "calf")
    ]
    ranges = model.jnt_range[leg_joint_ids]
    balance = As2BalanceController(model, data, STANDING_BASE_HEIGHT_M)
    arm = MujocoArmBridge(model)
    base = KinematicBaseBridge(model)
    gait = TrotGaitBridge()
    posture = DynamicPostureBridge()
    stopped = False

    def stop(_signum, _frame) -> None:
        nonlocal stopped
        stopped = True

    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)

    input_stream = None
    viewer_context = None
    viewer = None
    try:
        if not args.headless:
            viewer_context = mujoco.viewer.launch_passive(model, data)
            viewer = viewer_context.__enter__()
            viewer.cam.distance = 2.2
            viewer.cam.azimuth = 135
            viewer.cam.elevation = -18
            viewer.sync()
        print("Moving simulated Piper to locomotion init…", flush=True)
        interpolate_arm(model, data, arm, nominal, leg_ids,
                        INIT_DURATION_S, viewer, balance, MANIPULATION_INIT_RAD)

        input_stream = ScriptedPicoInput()
        print("PICO-shaped scripted input ready (50 Hz; no PICO/SDK/hardware).", flush=True)
        print("Left grip enables motion; right stick=forward/yaw, left stick=pitch/roll; B/stale=stop.", flush=True)

        next_command = data.time
        next_render = data.time
        last_report = time.monotonic()
        started = last_report
        wall_start = started
        sim_start = data.time
        last_axes = np.zeros(4)
        sample = None

        while not stopped and (viewer is None or viewer.is_running()):
            if args.duration is not None and time.monotonic() - started >= args.duration:
                break

            if data.time + 1e-12 >= next_command:
                sample = input_stream.read()
                next_command += COMMAND_DT
                last_axes = np.r_[sample.right_axis[:2], sample.left_axis[:2]]
                guarded = sample.stale or sample.b_button or not np.all(np.isfinite(last_axes))
                if guarded:
                    base.stop()
                else:
                    base.command_body_layout(
                        sample.right_axis, sample.left_axis, sample.left_grip, False
                    )

            base.update_body_commands(model.opt.timestep)
            posture_target = posture.target(
                nominal, base.pitch_target, base.roll_target, model.opt.timestep
            )
            target = gait.target(
                posture_target, base.linear, base.angular, model.opt.timestep
            )
            target = np.clip(target, ranges[:, 0], ranges[:, 1])
            balance_torque = balance.torques(
                data, base.linear, base.angular, base.pitch_target, base.roll_target
            )
            leg_pd(model, data, target, *leg_ids, balance_torque=balance_torque)
            mujoco.mj_step(model, data)

            if viewer is not None and data.time + 1e-12 >= next_render:
                viewer.sync()
                next_render += RENDER_DT

            now = time.monotonic()
            if now - last_report >= 0.25:
                stale = sample.stale if sample is not None else True
                grip = sample.left_grip if sample is not None else 0.0
                b_button = sample.b_button if sample is not None else False
                print(
                    f"R[{last_axes[0]:+.2f},{last_axes[1]:+.2f}] "
                    f"L[{last_axes[2]:+.2f},{last_axes[3]:+.2f}] "
                    f"grip={grip:.2f} B={int(b_button)} stale={int(stale)} | "
                    f"case={input_stream.segment} | "
                    f"v={base.linear:+.2f}m/s yaw={base.angular:+.2f}rad/s "
                    f"pitch={np.degrees(base.pitch_target):+.1f}° "
                    f"roll={np.degrees(base.roll_target):+.1f}° "
                    f"z={data.qpos[2]:.2f} contacts={len(balance._stance_feet(data))}",
                    flush=True,
                )
                last_report = now

            expected = wall_start + data.time - sim_start
            delay = expected - time.monotonic()
            if delay > 0:
                time.sleep(delay)

        base.stop()
        print("Controller-input replay stopped; no PICO or robot hardware was used.", flush=True)
        return 0
    finally:
        base.stop()
        if viewer_context is not None:
            viewer_context.__exit__(None, None, None)


if __name__ == "__main__":
    raise SystemExit(main())
