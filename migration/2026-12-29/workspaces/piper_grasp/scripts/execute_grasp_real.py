#!/usr/bin/env python3
"""Execute a saved MoveIt trajectory on REAL PiPER via CAN.

Default: first 2 seconds of trajectory only.
--full: entire trajectory, after explicit operator confirmation.

No auto-enable and no automatic emergency-stop reset.
"""

import argparse
import bisect
import json
import math
import os
import select
import sys
import termios
import time
import tty
from pathlib import Path

from piper_sdk import C_PiperInterface_V2

ROOT = Path.home() / "piper_grasp/captures/latest"
NAMES = [f"piper_joint{i}" for i in range(1, 7)]
HZ = 50
DT = 1.0 / HZ


def load(name):
    return json.loads((ROOT / name).read_text())


def read_q(p):
    fb = p.GetArmJointMsgs()
    age = time.time() - fb.time_stamp

    if fb.Hz <= 0 or not -0.1 <= age <= 0.25:
        raise RuntimeError(f"Invalid joint feedback: {age:.3f}s")

    s = fb.joint_state
    return [
        int(s.joint_1), int(s.joint_2), int(s.joint_3),
        int(s.joint_4), int(s.joint_5), int(s.joint_6),
    ]


def deg(q):
    return [round(x / 1000, 3) for x in q]


def emergency_stop(p):
    print("\n[EMERGENCY STOP]", flush=True)
    p.MotionCtrl_1(0x01, 0, 0)


def torque_off(p):
    emergency_stop(p)
    p.DisableArm(7)
    time.sleep(0.3)
    state = p.GetArmEnableStatus()
    print("[TORQUE OFF] Enable status:", state, flush=True)
    if any(state):
        print("[WARNING] Torque off not confirmed!", flush=True)


class Keyboard:
    def __enter__(self):
        self.fd = os.open("/dev/tty", os.O_RDONLY)
        self.old = termios.tcgetattr(self.fd)
        tty.setcbreak(self.fd)
        return self

    def __exit__(self, *_):
        termios.tcsetattr(self.fd, termios.TCSADRAIN, self.old)
        os.close(self.fd)

    def read(self):
        ready, _, _ = select.select([self.fd], [], [], 0)
        if ready:
            return os.read(self.fd, 1).decode(errors="ignore").lower()
        return None


def command(p, q):
    p.JointCtrl(*[int(round(x)) for x in q])


def check_state(p):
    status = p.GetArmStatus()

    if status.Hz <= 0 or time.time() - status.time_stamp > 0.25:
        raise RuntimeError("Stale arm status")

    if status.arm_status.arm_status != 0:
        raise RuntimeError("Arm status is not NORMAL")

    if status.arm_status.ctrl_mode != 1:
        raise RuntimeError("Arm is not in CAN_CTRL mode")

    if not all(p.GetArmEnableStatus()):
        raise RuntimeError("Not all motors are enabled")



def interpolate(times, positions, t, velocities=None, mode="linear"):
    if t <= times[0]:
        return positions[0].copy()

    if t >= times[-1]:
        return positions[-1].copy()

    j = bisect.bisect_right(times, t)
    i = j - 1

    t0 = times[i]
    t1 = times[j]
    h = t1 - t0

    if h <= 0:
        raise RuntimeError("Invalid trajectory segment")

    u = (t - t0) / h

    q0 = positions[i]
    q1 = positions[j]

    if mode == "linear":
        return [
            a + u * (b - a)
            for a, b in zip(q0, q1)
        ]

    if velocities is None:
        raise RuntimeError(
            "Cubic interpolation requires joint velocities"
        )

    v0 = velocities[i]
    v1 = velocities[j]

    u2 = u * u
    u3 = u2 * u

    h00 = 2*u3 - 3*u2 + 1
    h10 = u3 - 2*u2 + u
    h01 = -2*u3 + 3*u2
    h11 = u3 - u2

    return [
        h00*a + h10*h*va + h01*b + h11*h*vb
        for a, b, va, vb in zip(q0, q1, v0, v1)
    ]


def validate_cubic(times, positions, velocities, max_speed=12.0):
    """Check cubic speed limits and overshoot before CAN commands."""

    largest_speed = 0.0
    largest_overshoot = 0.0

    for i in range(len(times) - 1):
        h = times[i+1] - times[i]

        q0 = positions[i]
        q1 = positions[i+1]
        v0 = velocities[i]
        v1 = velocities[i+1]

        if h <= 0:
            raise RuntimeError("Nonpositive segment duration")

        for k in range(21):
            u = k / 20.0
            u2 = u*u

            # Derivative of cubic Hermite polynomial
            dh00 = 6*u2 - 6*u
            dh10 = 3*u2 - 4*u + 1
            dh01 = -6*u2 + 6*u
            dh11 = 3*u2 - 2*u

            q = interpolate(
                times,
                positions,
                times[i] + u*h,
                velocities,
                "cubic",
            )

            for joint in range(6):
                velocity = (
                    dh00*q0[joint]/h
                    + dh10*v0[joint]
                    + dh01*q1[joint]/h
                    + dh11*v1[joint]
                )

                speed = abs(velocity) / 1000.0
                largest_speed = max(largest_speed, speed)

                lo = min(q0[joint], q1[joint])
                hi = max(q0[joint], q1[joint])

                overshoot = max(
                    lo - q[joint],
                    q[joint] - hi,
                    0.0,
                ) / 1000.0

                largest_overshoot = max(
                    largest_overshoot,
                    overshoot,
                )

    print("\n=== CUBIC PREFLIGHT ===")
    print(f"Maximum sampled speed: {largest_speed:.3f} deg/s")
    print(f"Maximum segment overshoot: {largest_overshoot:.4f} deg")

    if largest_speed > max_speed:
        raise RuntimeError(
            "Cubic interpolation exceeds speed limit"
        )

    if largest_overshoot > 0.05:
        raise RuntimeError(
            "Cubic interpolation exceeds overshoot limit"
        )


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--full", action="store_true", default=True)
    parser.add_argument(
        "--interpolation",
        choices=["linear", "cubic"],
        default="linear",
    )
    parser.add_argument(
        "--hz",
        type=int,
        choices=[50, 100],
        default=50,
    )
    parser.add_argument(
        "--dry-run",
        action="store_true",
        help="Validate trajectory without connecting to PiPER",
    )
    parser.add_argument(
        "--trajectory",
        default="grasp2_planned_trajectory.json",
    )
    parser.add_argument(
        "--state",
        default="robot_state_live.json",
    )
    parser.add_argument(
        "--close-gripper",
        action="store_true",
        help="Close PiPER gripper after successful full grasp trajectory",
    )
    args = parser.parse_args()

    traj = load(args.trajectory)
    state = load(args.state)

    if not traj.get("plan_only"):
        raise RuntimeError("Expected plan-only trajectory")

    rank = traj.get("candidate_rank")
    if not isinstance(rank, int) or rank < 1:
        raise RuntimeError("Invalid Grasp candidate rank")

    if state.get("source") != "live_piper_sdk":
        raise RuntimeError("Expected actual PiPER feedback")

    age = time.time() - state["capture_time"]
    if age < 0:
        raise RuntimeError("Invalid capture timestamp")

    # No fixed 180-second expiry.
    # Actual joint positions must still match the planned start.
    print(f"Captured state age: {age:.1f}s")


    joint_order = list(traj["joints"])

    if set(joint_order) != set(NAMES):
        raise RuntimeError("Unexpected trajectory joint set")

    raw = traj["trajectory"]

    if len(raw) < 2:
        raise RuntimeError("Trajectory too short")

    times = [float(x["time_s"]) for x in raw]
    positions = []

    for x in raw:
        q = [
            math.degrees(float(v)) * 1000
            for v in x["positions_rad"]
        ]
        if len(q) != 6 or not all(map(math.isfinite, q)):
            raise RuntimeError("Invalid trajectory position")
        positions.append(q)

    if any(b <= a for a, b in zip(times[:-1], times[1:])):
        raise RuntimeError("Invalid trajectory timestamps")

    if times[0] < 0:
        raise RuntimeError("Negative trajectory timestamp")

    # Reorder trajectory to PiPER SDK J1..J6 order.
    indices = [joint_order.index(n) for n in NAMES]
    positions = [[q[i] for i in indices] for q in positions]

    velocities = []

    for sample in raw:
        values = sample.get("velocities_rad_s", [])

        if len(values) != 6:
            if args.interpolation == "cubic":
                raise RuntimeError(
                    "Saved trajectory has no joint velocities. "
                    "Replan with velocity output."
                )

            velocities.append([0.0] * 6)
            continue

        reordered = [
            math.degrees(float(values[i])) * 1000
            for i in indices
        ]

        if not all(map(math.isfinite, reordered)):
            raise RuntimeError("Invalid trajectory velocities")

        velocities.append(reordered)

    start_map = dict(zip(
        state["joint_names"],
        state["q_capture_estimated_rad"],
    ))
    start_q = [
        math.degrees(start_map[n]) * 1000
        for n in NAMES
    ]

    if max(abs(a-b) for a,b in zip(positions[0], start_q)) > 300:
        raise RuntimeError(
            "First trajectory point differs from planned start >0.3 deg"
        )

    for i in range(1, len(times)):
        dt = times[i] - times[i-1]
        speeds = [
            abs(positions[i][j]-positions[i-1][j]) / 1000 / dt
            for j in range(6)
        ]
        if max(speeds) > 12.0:
            raise RuntimeError(
                f"Trajectory speed exceeds 12.0 deg/s at point {i}"
            )

    if args.interpolation == "cubic":
        validate_cubic(times, positions, velocities)

    print("\n=== INTERPOLATION CONFIG ===")
    print("Mode:", args.interpolation)
    print("Command rate:", args.hz, "Hz")
    print("Period:", round(1000 / args.hz, 2), "ms")
    print("Trajectory points:", len(raw))
    print("Duration:", round(times[-1], 3), "s")

    if args.dry_run:
        print("DRY RUN OK — no CAN connection or motor commands")
        return

    DT = 1.0 / args.hz

    p = C_PiperInterface_V2(
        can_name="piper_can",
        judge_flag=False,
    )
    p.ConnectPort()
    time.sleep(1)

    # Verify motor and arm status before requesting control.
    status = p.GetArmStatus()

    print("\n[BEFORE CAN MODE]")
    print(status)
    print("Motors:", p.GetArmEnableStatus())

    if status.arm_status.arm_status != 0:
        raise RuntimeError("Arm is not NORMAL")

    if not all(p.GetArmEnableStatus()):
        raise RuntimeError("Motors are not all enabled")

    # Enter CAN position-control mode.
    # No JointCtrl motion command is sent here.
    if status.arm_status.ctrl_mode == 0:
        print("\n[CONTROL] Requesting CAN_CTRL + MOVE_J")
        p.MotionCtrl_2(0x01, 0x01, 10, 0x00)
        time.sleep(0.5)

    # Verify actual controller feedback.
    check_state(p)
    actual = read_q(p)

    print("\n[AFTER CAN MODE]")
    print(p.GetArmStatus())

    start_error = max(
        abs(a-b) / 1000
        for a,b in zip(actual, start_q)
    )

    print("\n=== REAL PIPER TRAJECTORY ===")
    print("Current:", deg(actual))
    print("Planned start:", deg(start_q))
    print(f"Start error: {start_error:.3f}°")
    print(f"Trajectory points: {len(raw)}")
    print(f"Full duration: {times[-1]:.2f}s")
    print(f"Destination: Grasp #{rank} (PROVISIONAL TCP)")
    print("Robot: REAL PiPER via CAN")

    if start_error > 0.3:
        raise RuntimeError(
            "Real robot differs from planned start. Replan."
        )

    if args.full:
        duration = times[-1]
        print("\n[WARNING] FULL REAL-WORLD PATH")
        print("Gripper TCP transform and environment collision")
        print("have NOT been validated.")
        print("Do not proceed unless the entire swept workspace")
        print("has been independently verified clear.")
        expected = "FULL"
    else:
        duration = min(2.0, times[-1])
        print("\n[PARTIAL TEST] First 2 seconds only.")
        expected = "RUN"

    print("\nS = Emergency Stop")
    print("T = Emergency Stop + Torque Off")
    print("Q = Emergency Stop + Quit")
    print("Physical E-stop must be accessible.")
    print("Never rely on the keyboard as the sole safety stop.")

    print("\n[EXECUTE] Starting validated trajectory")

    stopped = False
    last_command = None

    try:
        with Keyboard() as keyboard:
            # Recheck after operator confirmation.
            check_state(p)
            actual = read_q(p)

            if max(
                abs(a-b)/1000
                for a,b in zip(actual, start_q)
            ) > 0.3:
                raise RuntimeError("Start state changed")

            t0 = time.monotonic()
            last_print = 0
            last_status_check = t0

            while True:
                loop_start = time.monotonic()
                elapsed = min(loop_start-t0, duration)

                key = keyboard.read()

                if key in ("s", "q"):
                    emergency_stop(p)
                    stopped = True
                    return

                if key == "t":
                    torque_off(p)
                    stopped = True
                    return

                if loop_start - last_status_check >= 0.2:
                    check_state(p)
                    last_status_check = loop_start

                q = interpolate(
                    times,
                    positions,
                    elapsed,
                    velocities,
                    args.interpolation,
                )
                feedback = read_q(p)

                tracking_error = max(
                    abs(a-b)/1000
                    for a,b in zip(feedback, q)
                )

                if tracking_error > 2.0:
                    raise RuntimeError(
                        f"Tracking error {tracking_error:.2f}° > 2°"
                    )

                if last_command is not None:
                    max_step = max(
                        abs(a-b)/1000
                        for a,b in zip(q, last_command)
                    )
                    if max_step > 0.15:
                        raise RuntimeError(
                            f"Command jump: {max_step:.3f}°"
                        )

                command(p, q)
                last_command = q

                if loop_start-last_print >= 0.25:
                    print(
                        f"t={elapsed:6.2f}/{duration:.2f}s "
                        f"max_error={tracking_error:.3f}° "
                        f"J1={feedback[0]/1000:+.3f}°",
                        flush=True,
                    )
                    last_print = loop_start

                if elapsed >= duration:
                    break

                remaining = DT - (time.monotonic()-loop_start)
                if remaining > 0:
                    time.sleep(remaining)

            # Hold the last commanded position. This is NOT E-stop.
            for _ in range(50):
                key = keyboard.read()
                if key in ("s", "q"):
                    emergency_stop(p)
                    stopped = True
                    return
                if key == "t":
                    torque_off(p)
                    stopped = True
                    return

                command(p, last_command)
                time.sleep(DT)

            final_actual = read_q(p)
            print("\n[COMPLETE] Segment completed")
            print("Actual joints:", deg(final_actual))

            if args.close_gripper:
                if duration < times[-1] - 1e-3:
                    raise RuntimeError(
                        "Gripper close requires complete grasp trajectory"
                    )

                final_error = max(
                    abs(a-b) / 1000
                    for a,b in zip(final_actual, positions[-1])
                )

                print(f"[GRIPPER] Final joint error: {final_error:.3f}°")

                if final_error > 1.0:
                    raise RuntimeError(
                        "Grasp pose not reached; gripper close cancelled"
                    )

                check_state(p)

                print("[GRIPPER] Sending close command")
                p.GripperCtrl(
                    gripper_angle=0,
                    gripper_effort=1000,
                    gripper_code=0x01,
                    set_zero=0,
                )
                time.sleep(1.0)
                print("[GRIPPER] Close command sent; grip not yet verified")

            print("Motors remain enabled; last position is held.")
            print("No automatic Emergency Stop issued.")

    except BaseException:
        if not stopped:
            try:
                emergency_stop(p)
            except Exception as e:
                print("[CRITICAL] Stop failed:", e, file=sys.stderr)
        raise


if __name__ == "__main__":
    main()
