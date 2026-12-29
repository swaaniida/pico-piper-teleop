#!/usr/bin/env python3
"""Interactive PiPER return-to-pose controller.

r: Plan and move to Ready Pose
i: Plan and move to Initial Pose
s: SDK Emergency Stop
t: Emergency Stop + Torque Off
q: Quit

Motion planning: MoveIt
Motion execution: real PiPER CAN
"""

import json
import math
import os
import select
import subprocess
import sys
import termios
import time
import tty
from pathlib import Path

from piper_sdk import C_PiperInterface_V2

ROOT = Path.home() / "piper_grasp"
POSES = ROOT / "config/robot_poses.json"
PLANNER = ROOT / "scripts/plan_to_pose.py"
TRAJECTORY = ROOT / "captures/latest/pose_return.json"

JOINTS = [f"piper_joint{i}" for i in range(1, 7)]
DT = 0.02

piper = C_PiperInterface_V2(
    can_name="piper_can",
    judge_flag=False,
)


class Keyboard:
    def __enter__(self):
        self.fd = os.open("/dev/tty", os.O_RDONLY)
        self.old = termios.tcgetattr(self.fd)
        tty.setcbreak(self.fd)
        return self

    def __exit__(self, *args):
        termios.tcsetattr(
            self.fd, termios.TCSADRAIN, self.old
        )
        os.close(self.fd)

    def read(self, timeout=0):
        ready, _, _ = select.select(
            [self.fd], [], [], timeout
        )

        if not ready:
            return None

        return os.read(self.fd, 1).decode(
            errors="ignore"
        ).lower()


def read_joints():
    fb = piper.GetArmJointMsgs()

    age = time.time() - fb.time_stamp

    if fb.Hz <= 0 or not -0.1 <= age <= 0.25:
        raise RuntimeError("Invalid joint feedback")

    s = fb.joint_state

    raw = [
        s.joint_1, s.joint_2, s.joint_3,
        s.joint_4, s.joint_5, s.joint_6,
    ]

    return [v / 1000.0 for v in raw]


def stop():
    print("\n[STOP] Emergency Stop requested", flush=True)
    piper.MotionCtrl_1(0x01, 0, 0)


def torque_off():
    stop()
    piper.DisableArm(7)
    time.sleep(0.3)

    status = piper.GetArmEnableStatus()
    print("[TORQUE OFF]", status, flush=True)

    if any(status):
        raise RuntimeError("Torque OFF not confirmed")


def status_ok():
    s = piper.GetArmStatus()

    if s.Hz <= 0 or time.time() - s.time_stamp > 0.25:
        raise RuntimeError("Stale arm status")

    if s.arm_status.arm_status != 0:
        raise RuntimeError(
            f"Arm not NORMAL: {s.arm_status.arm_status}"
        )

    if s.arm_status.ctrl_mode != 1:
        raise RuntimeError("Arm is not in CAN_CTRL")

    if not all(piper.GetArmEnableStatus()):
        raise RuntimeError(
            "Motors disabled. Enable at current pose first."
        )


def ensure_can_mode():
    # Wait for fresh CAN feedback before checking motor state.
    deadline = time.monotonic() + 3.0

    while time.monotonic() < deadline:
        s = piper.GetArmStatus()
        enabled = piper.GetArmEnableStatus()

        fresh = (
            s.Hz > 0
            and -0.1 <= time.time() - s.time_stamp <= 0.5
        )

        if not fresh:
            time.sleep(0.1)
            continue

        if s.arm_status.arm_status != 0:
            raise RuntimeError(
                f"Arm status is not NORMAL: {s.arm_status.arm_status}"
            )

        if not all(enabled):
            time.sleep(0.1)
            continue

        if s.arm_status.ctrl_mode != 1:
            piper.MotionCtrl_2(0x01, 0x01, 10, 0x00)
            time.sleep(0.5)

        status_ok()
        return

    raise RuntimeError(
        "Fresh CAN feedback received but motors are not "
        "confirmed enabled within 3 seconds."
    )


def plan(start, goal):
    TRAJECTORY.parent.mkdir(parents=True, exist_ok=True)

    cmd = [
        "/usr/bin/python3",
        str(PLANNER),
        "--start-deg",
        *[str(x) for x in start],
        "--goal-deg",
        *[str(x) for x in goal],
        "--output",
        str(TRAJECTORY),
    ]

    subprocess.run(cmd, check=True)

    return json.loads(TRAJECTORY.read_text())


def interpolate(points, t, indices):
    if t <= points[0]["time_s"]:
        q = points[0]["positions_rad"]
    elif t >= points[-1]["time_s"]:
        q = points[-1]["positions_rad"]
    else:
        lo, hi = 0, len(points) - 1

        while hi - lo > 1:
            mid = (lo + hi) // 2

            if points[mid]["time_s"] <= t:
                lo = mid
            else:
                hi = mid

        a, b = points[lo], points[hi]

        alpha = (
            (t - a["time_s"])
            / (b["time_s"] - a["time_s"])
        )

        q = [
            x + alpha * (y - x)
            for x, y in zip(
                a["positions_rad"],
                b["positions_rad"],
            )
        ]

    return [
        math.degrees(q[i]) for i in indices
    ]


def execute(traj):
    names = traj["joints"]

    if set(names) != set(JOINTS):
        raise RuntimeError("Invalid joint names")

    indices = [names.index(j) for j in JOINTS]
    points = traj["trajectory"]
    duration = traj["duration_s"]

    if len(points) < 2:
        raise RuntimeError("Invalid trajectory")

    previous_t = -1.0
    previous_q = None

    for p in points:
        t = p["time_s"]
        q = [
            math.degrees(p["positions_rad"][i])
            for i in indices
        ]

        if t <= previous_t:
            raise RuntimeError("Invalid timestamps")

        if previous_q is not None:
            speed = max(
                abs(a-b) / (t-previous_t)
                for a, b in zip(q, previous_q)
            )

            if speed > 18.0:
                raise RuntimeError(
                    f"Trajectory speed too high: {speed:.2f} deg/s"
                )

        previous_t = t
        previous_q = q

    ensure_can_mode()

    actual = read_joints()

    if max(
        abs(a-b)
        for a, b in zip(actual, traj["start_deg"])
    ) > 0.3:
        raise RuntimeError(
            "Actual joints differ from planned start"
        )

    print(
        f"\n[MOVING] {len(points)} points / "
        f"{duration:.2f}s",
        flush=True,
    )
    print("S=STOP | T=TORQUE OFF")

    last_q = None
    last_print = 0

    with Keyboard() as keyboard:
        t0 = time.monotonic()
        next_status = t0

        try:
            while True:
                now = time.monotonic()
                elapsed = min(now-t0, duration)

                key = keyboard.read()

                if key == "s":
                    stop()
                    return "stopped"

                if key == "t":
                    torque_off()
                    return "torque_off"

                q = interpolate(points, elapsed, indices)
                actual = read_joints()

                error = max(
                    abs(a-b) for a, b in zip(q, actual)
                )

                if error > 2.0:
                    raise RuntimeError(
                        f"Tracking error: {error:.3f} degrees"
                    )

                if last_q is not None:
                    step = max(
                        abs(a-b) for a, b in zip(q, last_q)
                    )

                    if step > 18.0 * DT + 0.02:
                        raise RuntimeError(
                            f"Command jump: {step:.3f} degrees"
                        )

                if now >= next_status:
                    status_ok()
                    next_status = now + 0.2

                piper.JointCtrl(
                    *[round(x * 1000) for x in q]
                )

                last_q = q

                if now - last_print > 0.5:
                    print(
                        f"t={elapsed:.1f}/{duration:.1f}s "
                        f"error={error:.3f}°",
                        flush=True,
                    )
                    last_print = now

                if elapsed >= duration:
                    break

                delay = DT - (time.monotonic()-now)
                if delay > 0:
                    time.sleep(delay)

            # Hold target briefly and verify final feedback.
            for _ in range(50):
                key = keyboard.read()

                if key == "s":
                    stop()
                    return "stopped"

                if key == "t":
                    torque_off()
                    return "torque_off"

                actual = read_joints()

                if max(
                    abs(a-b) for a, b in zip(last_q, actual)
                ) > 2.0:
                    raise RuntimeError("Final tracking error")

                piper.JointCtrl(
                    *[round(x * 1000) for x in last_q]
                )
                time.sleep(DT)

            print("[COMPLETE]", read_joints(), flush=True)
            return "complete"

        except BaseException:
            try:
                stop()
            except Exception as e:
                print("STOP FAILED:", e, file=sys.stderr)
            raise


def main():
    piper.ConnectPort()
    time.sleep(1)

    print("\n=== PIPER POSE CONTROLLER ===")
    print("R : Return to READY")
    print("I : Return to INITIAL")
    print("S : Emergency STOP")
    print("T : Emergency STOP + TORQUE OFF")
    print("Q : Quit")
    print("\nPhysical E-stop must be accessible.")

    while True:
        print("\nCurrent:", read_joints())
        print("Motors:", piper.GetArmEnableStatus())
        print("\nPress R / I / S / T / Q")

        with Keyboard() as keyboard:
            key = keyboard.read(timeout=None)

        if key == "q":
            print("Controller exited.")
            return

        if key == "s":
            stop()
            continue

        if key == "t":
            torque_off()
            continue

        if key not in ("r", "i"):
            continue

        pose_name = "ready" if key == "r" else "initial"
        config = json.loads(POSES.read_text())
        pose = config[pose_name]

        if not pose.get("verified_on_real_robot", False):
            print(
                f"[BLOCKED] {pose_name} pose is not "
                "verified on the physical robot."
            )
            continue

        goal = pose["joints_deg"]

        if len(goal) != 6 or not all(
            math.isfinite(float(x)) for x in goal
        ):
            print("[ERROR] Invalid goal joint values")
            continue

        if not all(piper.GetArmEnableStatus()):
            print(
                "[BLOCKED] Motors are disabled. "
                "Run enable_hold.py first."
            )
            continue

        # Never automatically clear a latched emergency stop.
        # An explicit operator action is required.
        s = piper.GetArmStatus()

        if s.arm_status.ctrl_mode != 1:
            print(
                "[BLOCKED] CAN_CTRL not active. "
                "Recover controller safely before moving."
            )
            continue

        start = read_joints()

        print(f"\n[PLAN] Current -> {pose_name.upper()}")
        print("Start:", start)
        print("Goal: ", goal)

        try:
            traj = plan(start, goal)

            print(
                "\nWARNING: Execute only if the complete "
                "workspace is clear and the pose is validated."
            )

            result = execute(traj)

            if result == "stopped":
                print(
                    "[STOPPED] To use R/I again, "
                    "recover the emergency-stop state first."
                )

        except Exception as e:
            print("[ERROR]", e)


if __name__ == "__main__":
    main()
