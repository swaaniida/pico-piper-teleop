#!/usr/bin/env python3
"""PICO teleoperation for the simulated Unitree As2 + AgileX Piper only."""

from __future__ import annotations

import argparse
import os
from pathlib import Path
import signal
import sys
import time


def _bootstrap_xr_runtime() -> None:
    """Load the XR SDK's newer C++ runtime before MuJoCo imports libstdc++."""
    if Path(sys.argv[0]).name not in {
        "pico_mujoco_teleop.py", "pico_mujoco_body_teleop.py"
    }:
        return
    if "--no-pico" in sys.argv or "--mock-input" in sys.argv:
        return
    if os.environ.get("PICO_MUJOCO_RUNTIME_READY") == "1":
        return
    candidates = [
        Path.home() / "miniconda3/envs/piper-xr/lib",
        Path("/opt/apps/roboticsservice/lib"),
    ]
    runtime_dirs = [str(path) for path in candidates if path.is_dir()]
    if not runtime_dirs:
        return
    environment = os.environ.copy()
    old_path = environment.get("LD_LIBRARY_PATH", "")
    environment["LD_LIBRARY_PATH"] = ":".join(runtime_dirs + ([old_path] if old_path else []))
    environment["PICO_MUJOCO_RUNTIME_READY"] = "1"
    os.execve(sys.executable, [sys.executable, *sys.argv], environment)


_bootstrap_xr_runtime()

import mujoco
import mujoco.viewer
import numpy as np

from mujoco_arm_bridge import LOCOMOTION_INIT_RAD, MANIPULATION_INIT_RAD, MujocoArmBridge
from mujoco_balance import As2BalanceController, STANDING_BASE_HEIGHT_M
from mujoco_base_bridge import DynamicPostureBridge, KinematicBaseBridge, TrotGaitBridge
from pico_input import MockPicoInput, PicoInput


ROOT = Path(__file__).resolve().parent
CONTROL_HZ = 50.0
COMMAND_DT = 1.0 / CONTROL_HZ
GRIP_ON = 0.8
GRIP_OFF = 0.5
INIT_DURATION_S = 3.0
INIT_RETURN_DURATION_S = 2.0


def ids(model: mujoco.MjModel, obj: mujoco.mjtObj, names: list[str]) -> np.ndarray:
    result = np.array([mujoco.mj_name2id(model, obj, name) for name in names])
    if np.any(result < 0):
        missing = [name for name, index in zip(names, result) if index < 0]
        raise RuntimeError(f"model objects are missing: {missing}")
    return result


def configure_pose(model: mujoco.MjModel, data: mujoco.MjData,
                   sit: bool, forward_floor: bool) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    leg_names = [
        f"{corner}_{joint}_joint"
        for corner in ("FL", "FR", "RL", "RR")
        for joint in ("hip", "thigh", "calf")
    ]
    leg_joint_ids = ids(model, mujoco.mjtObj.mjOBJ_JOINT, leg_names)
    leg_qpos_ids = model.jnt_qposadr[leg_joint_ids].astype(int)
    leg_dof_ids = model.jnt_dofadr[leg_joint_ids].astype(int)
    leg_actuator_ids = ids(model, mujoco.mjtObj.mjOBJ_ACTUATOR,
                           [name.removesuffix("_joint") for name in leg_names])
    if sit:
        data.qpos[2] = 0.12
        data.qpos[leg_qpos_ids] = np.tile([0.0, 1.40, -2.60], 4)
    elif forward_floor:
        tilt = np.deg2rad(21.0)
        data.qpos[2] = 0.205
        data.qpos[3:7] = [np.cos(tilt / 2), 0.0, np.sin(tilt / 2), 0.0]
        data.qpos[leg_qpos_ids] = np.array(
            [0.0, 1.30, -2.45] * 2 + [0.0, 0.85, -1.70] * 2
        )
    mujoco.mj_forward(model, data)
    return leg_qpos_ids, leg_dof_ids, leg_actuator_ids


def leg_pd(model: mujoco.MjModel, data: mujoco.MjData, target: np.ndarray,
           qpos_ids: np.ndarray, dof_ids: np.ndarray,
           actuator_ids: np.ndarray, balance_torque: np.ndarray | None = None) -> None:
    # The source model uses torque motors. These gains are required for the
    # legs to track swing targets under the As2 + Piper payload; the former
    # 45/55 gains only produced a few degrees of visible motion.
    kp = np.tile([100.0, 160.0, 180.0], 4)
    kd = np.tile([4.0, 6.0, 6.0], 4)
    torque = kp * (target - data.qpos[qpos_ids]) - kd * data.qvel[dof_ids]
    if balance_torque is not None:
        torque += balance_torque
    limits = model.actuator_ctrlrange[actuator_ids]
    data.ctrl[actuator_ids] = np.clip(torque, limits[:, 0], limits[:, 1])


def interpolate_arm(model: mujoco.MjModel, data: mujoco.MjData,
                    arm: MujocoArmBridge, leg_target: np.ndarray,
                    leg_ids: tuple[np.ndarray, np.ndarray, np.ndarray],
                    duration: float, viewer=None,
                    balance: As2BalanceController | None = None,
                    arm_target: np.ndarray = LOCOMOTION_INIT_RAD) -> None:
    start = arm.current_joints(data)
    steps = max(1, int(duration / model.opt.timestep))
    for step in range(steps):
        progress = min((step + 1) / steps, 1.0)
        alpha = 10.0 * progress**3 - 15.0 * progress**4 + 6.0 * progress**5
        target = start + alpha * (arm_target - start)
        data.ctrl[arm.actuator_ids] = target
        arm.last_target = target.copy()
        balance_torque = balance.torques(data, 0.0, 0.0) if balance is not None else None
        leg_pd(model, data, leg_target, *leg_ids, balance_torque=balance_torque)
        mujoco.mj_step(model, data)
        if viewer is not None and step % 5 == 0:
            viewer.sync()
    arm.last_target = arm_target.copy()
    data.ctrl[arm.actuator_ids] = arm.last_target


def main(argv: list[str] | None = None) -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--model", type=Path, default=ROOT / "models/as2_piper.xml")
    parser.add_argument("--no-pico", "--mock-input", dest="no_pico", action="store_true",
                        help="use deterministic simulator-only scripted PICO input")
    parser.add_argument("--reverse-gripper", action="store_true")
    parser.add_argument("--no-leg-hold", action="store_true")
    parser.add_argument("--headless", action="store_true")
    parser.add_argument("--duration", type=float, default=None)
    parser.add_argument("--body-joystick-layout", action="store_true",
                        help=argparse.SUPPRESS)
    pose = parser.add_mutually_exclusive_group()
    pose.add_argument("--sit", action="store_true")
    pose.add_argument("--forward-floor", action="store_true")
    args = parser.parse_args(argv)

    model = mujoco.MjModel.from_xml_path(str(args.model.resolve()))
    data = mujoco.MjData(model)
    home = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_KEY, "home")
    mujoco.mj_resetDataKeyframe(model, data, home)
    leg_ids = configure_pose(model, data, args.sit, args.forward_floor)
    leg_target = data.qpos[leg_ids[0]].copy()
    leg_joint_ids = np.array([
        mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name)
        for name in [
            f"{corner}_{joint}_joint"
            for corner in ("FL", "FR", "RL", "RR")
            for joint in ("hip", "thigh", "calf")
        ]
    ])
    leg_ranges = model.jnt_range[leg_joint_ids]
    arm = MujocoArmBridge(model)
    base = KinematicBaseBridge(model)
    gait = TrotGaitBridge()
    posture = DynamicPostureBridge()
    stopped = False

    def request_stop(_signum, _frame) -> None:
        nonlocal stopped
        stopped = True

    signal.signal(signal.SIGINT, request_stop)
    signal.signal(signal.SIGTERM, request_stop)
    viewer_context = mujoco.viewer.launch_passive(model, data) if not args.headless else None
    viewer = viewer_context.__enter__() if viewer_context is not None else None
    input_device = None
    try:
        if viewer is not None:
            viewer.cam.distance = 2.2
            viewer.cam.azimuth = 155 if args.forward_floor else 135
            viewer.cam.elevation = -12 if args.forward_floor else -18
        # Do not let the free-base model sag during the three-second arm move
        # and then adopt that collapsed height as its desired standing height.
        balance = None
        if args.body_joystick_layout and not args.sit and not args.forward_floor and not args.no_leg_hold:
            balance = As2BalanceController(
                model, data, nominal_height=STANDING_BASE_HEIGHT_M
            )
        arm_init_target = (
            MANIPULATION_INIT_RAD if args.body_joystick_layout else LOCOMOTION_INIT_RAD
        )
        print("Moving Piper to selected manipulation init...", flush=True)
        interpolate_arm(model, data, arm, leg_target, leg_ids,
                        INIT_DURATION_S, viewer, balance, arm_init_target)
        if args.body_joystick_layout:
            print("Piper low-CoM forward manipulation pose reached.", flush=True)
        input_device = MockPicoInput() if args.no_pico else PicoInput()
        print(
            "READY: right grip=arm, trigger=gripper, left grip+sticks=base, "
            "A=arm init, B=hold",
            flush=True,
        )
        if balance is not None:
            print(
                f"As2 contact balance active (standing height {STANDING_BASE_HEIGHT_M:.2f} m)",
                flush=True,
            )
        if args.no_pico:
            print("MOCK mode: scripted commands affect MuJoCo only.", flush=True)

        clutch = False
        a_button_down = False
        arm_return_from: np.ndarray | None = None
        arm_return_started: float | None = None
        next_command_time = data.time
        wall_start = time.monotonic()
        simulation_start = data.time
        next_render_time = data.time
        last_timestamp = None
        timestamp_count = 0
        rate_started = wall_start
        rate_simulation_started = data.time
        last_rejection = ""
        last_base_report = 0.0
        while not stopped and (viewer is None or viewer.is_running()):
            if data.time + 1e-12 >= next_command_time:
                sample = input_device.read()
                next_command_time += COMMAND_DT
                if sample.timestamp_ns != last_timestamp:
                    timestamp_count += 1
                    last_timestamp = sample.timestamp_ns
                elapsed_rate = time.monotonic() - rate_started
                if elapsed_rate >= 2.0:
                    realtime_factor = (
                        data.time - rate_simulation_started
                    ) / elapsed_rate
                    print(
                        f"PICO command rate: {timestamp_count / elapsed_rate:.1f} Hz, "
                        f"simulation: {realtime_factor:.2f}x realtime",
                        flush=True,
                    )
                    timestamp_count = 0
                    rate_started = time.monotonic()
                    rate_simulation_started = data.time

                valid_pose = (
                    sample.right_pose.shape == (7,)
                    and np.all(np.isfinite(sample.right_pose))
                    and np.linalg.norm(sample.right_pose[3:7]) > 1e-8
                )
                guarded = sample.stale or sample.b_button or not valid_pose
                a_pressed = bool(sample.a_button)
                a_rising = a_pressed and not a_button_down
                a_button_down = a_pressed
                if a_rising and not guarded:
                    clutch = False
                    arm.hold(data)
                    arm_return_from = arm.current_joints(data)
                    arm_return_started = data.time
                    data.ctrl[arm.actuator_ids] = arm_return_from
                    arm.last_target = arm_return_from.copy()
                    base.stop()
                    print("A pressed: returning Piper arm to init pose", flush=True)
                if guarded:
                    if clutch:
                        print("CLUTCH OFF (stale/B/invalid); holding target", flush=True)
                    clutch = False
                    if arm_return_from is not None:
                        print("Arm init return interrupted by B/stale input", flush=True)
                    arm_return_from = None
                    arm_return_started = None
                    arm.hold(data)
                    base.stop()
                elif arm_return_from is not None:
                    # Ignore clutch and stick commands while the arm returns;
                    # the base remains stopped until the reset finishes.
                    clutch = False
                    base.stop()
                else:
                    grip_active = sample.right_grip > (GRIP_OFF if clutch else GRIP_ON)
                    if grip_active and not clutch:
                        arm.activate(data, sample.right_pose)
                        clutch = True
                        print("CLUTCH ON", flush=True)
                    elif clutch and not grip_active:
                        arm.hold(data)
                        clutch = False
                        print("CLUTCH OFF; holding target", flush=True)
                    if clutch and not arm.update(data, sample.right_pose):
                        if arm.last_rejection and arm.last_rejection != last_rejection:
                            print(f"IK target rejected: {arm.last_rejection}", flush=True)
                            last_rejection = arm.last_rejection
                    else:
                        last_rejection = ""
                    arm.set_gripper(data, sample.right_trigger, args.reverse_gripper)
                    if args.body_joystick_layout:
                        base.command_body_layout(
                            sample.right_axis, sample.left_axis,
                            sample.left_grip, False,
                        )
                    else:
                        base.command(
                            sample.left_axis, sample.right_axis,
                            sample.left_grip, False,
                        )
                    if (
                        (
                            abs(base.linear) > 1e-4
                            or abs(base.angular) > 1e-4
                            or abs(base.pitch_target) > 1e-4
                            or abs(base.roll_target) > 1e-4
                        )
                        and time.monotonic() - last_base_report >= 1.0
                    ):
                        attitude_status = ""
                        if args.body_joystick_layout:
                            attitude_status = (
                                f"pitch={np.degrees(base.pitch_target):+.1f} deg "
                                f"roll={np.degrees(base.roll_target):+.1f} deg "
                            )
                        print(
                            f"WALK linear={base.linear:+.3f} m/s "
                            f"yaw={base.angular:+.3f} rad/s "
                            f"{attitude_status}"
                            f"left_grip={sample.left_grip:.2f}",
                            flush=True,
                        )
                        last_base_report = time.monotonic()

            if arm_return_from is not None and arm_return_started is not None:
                progress = min(
                    max((data.time - arm_return_started) / INIT_RETURN_DURATION_S, 0.0),
                    1.0,
                )
                blend = 10.0 * progress**3 - 15.0 * progress**4 + 6.0 * progress**5
                target = arm_return_from + blend * (arm_init_target - arm_return_from)
                data.ctrl[arm.actuator_ids] = target
                arm.last_target = target.copy()
                if progress >= 1.0:
                    arm.last_target = arm_init_target.copy()
                    data.ctrl[arm.actuator_ids] = arm.last_target
                    arm_return_from = None
                    arm_return_started = None
                    print("Piper arm returned to init pose", flush=True)

            # The legacy layout retains its original kinematic visualization.
            # The body-layout executable moves only through foot contacts.
            if not args.body_joystick_layout:
                base.integrate(data, model.opt.timestep)
            else:
                base.update_body_commands(model.opt.timestep)
            if not args.no_leg_hold:
                posture_target = leg_target
                if args.body_joystick_layout:
                    posture_target = posture.target(
                        leg_target, base.pitch_target, base.roll_target,
                        model.opt.timestep,
                    )
                walking_target = gait.target(
                    posture_target, base.linear, base.angular, model.opt.timestep
                )
                walking_target = np.clip(
                    walking_target, leg_ranges[:, 0], leg_ranges[:, 1]
                )
                balance_torque = None
                if balance is not None:
                    balance_torque = balance.torques(
                        data, base.linear, base.angular,
                        base.pitch_target, base.roll_target,
                    )
                leg_pd(model, data, walking_target, *leg_ids,
                       balance_torque=balance_torque)
            mujoco.mj_step(model, data)
            # Rendering every 2 ms made the simulation run at ~0.1x realtime.
            # Physics remains at 500 Hz. MuJoCo's passive viewer sync also
            # waits for graphics, so publish state at 20 Hz to preserve 1x time.
            if viewer is not None and data.time + 1e-12 >= next_render_time:
                viewer.sync()
                next_render_time += 1.0 / 20.0
                if next_render_time < data.time:
                    next_render_time = data.time + 1.0 / 20.0
            if args.duration is not None and time.monotonic() - wall_start >= args.duration:
                break
            expected_wall_time = wall_start + (data.time - simulation_start)
            remaining = expected_wall_time - time.monotonic()
            if remaining > 0:
                time.sleep(remaining)
    finally:
        base.stop()
        arm.hold(data)
        if input_device is not None:
            input_device.close()
        if viewer_context is not None:
            viewer_context.__exit__(None, None, None)
        print("MuJoCo teleoperation stopped; final simulated command held.", flush=True)


if __name__ == "__main__":
    main()
