#!/usr/bin/env python3
import argparse
import json
import math
import os
import subprocess
import sys
import time
from pathlib import Path

from piper_sdk import C_PiperInterface_V2
import piper_pose_keyboard as ctrl

ROOT = Path.home() / "piper_grasp"
SCRIPTS = ROOT / "scripts"
LATEST = ROOT / "captures/latest"
CONFIG = ROOT / "config"
PYTHON = str(ROOT / ".venv/bin/python")
ROS_PYTHON = "/usr/bin/python3"
JOINTS = [f"piper_joint{i}" for i in range(1, 7)]

STAGES = {
    "camera": [
        "color.png",
        "depth.png",
        "camera_info.json",
        "robot_state.json",
    ],
    "roi": ["roi.json"],
    "inference": ["grasp_result.json"],
    "fk": ["grasp_base_frame.json"],
    "ik": ["grasp_ik_results.json"],
}


def run(command):
    print("\n$ " + " ".join(command), flush=True)
    subprocess.run(
        command,
        check=True,
        env=ros_environment(),
    )


def ros_environment():
    """Load ROS2 environment without set -u."""
    cmd = (
        "source /opt/ros/humble/setup.bash && "
        "source ~/piper_ros2_ws/install/setup.bash && "
        "env -0"
    )
    result = subprocess.run(
        ["bash", "-c", cmd],
        capture_output=True,
        check=True,
    )
    env = os.environ.copy()
    for entry in result.stdout.split(b"\0"):
        if b"=" in entry:
            key, value = entry.split(b"=", 1)
            env[key.decode()] = value.decode(
                errors="surrogateescape"
            )
    return env


def real_q():
    fb = ctrl.piper.GetArmJointMsgs()
    age = time.time() - fb.time_stamp
    if fb.Hz <= 0 or not -0.1 <= age <= 0.25:
        raise RuntimeError("Stale PiPER joint feedback")

    s = fb.joint_state
    return [
        getattr(s, f"joint_{i}") / 1000.0
        for i in range(1, 7)
    ]


def check_hardware():
    ctrl.ensure_can_mode()
    q0 = real_q()
    time.sleep(0.3)
    q1 = real_q()
    if max(abs(a-b) for a,b in zip(q0,q1)) > 0.1:
        raise RuntimeError("Robot is not stationary")
    return q1


def validate_trajectory(traj, max_speed=18.0):
    names = traj["joints"]
    pts = traj["trajectory"]

    if set(names) != set(JOINTS) or len(pts) < 2:
        raise RuntimeError("Invalid MoveIt trajectory")

    ix = [names.index(n) for n in JOINTS]
    last = None

    for p in pts:
        t = float(p["time_s"])
        q = [math.degrees(p["positions_rad"][i]) for i in ix]

        if not all(math.isfinite(x) for x in q):
            raise RuntimeError("Nonfinite joint angle")

        if last is not None:
            prev_t, prev_q = last
            dt = t - prev_t
            if dt <= 0:
                raise RuntimeError("Invalid trajectory time")
            v = max(
                abs(a-b)/dt for a,b in zip(q,prev_q)
            )
            if v > max_speed:
                raise RuntimeError(
                    f"Trajectory too fast: {v:.3f} deg/s"
                )
        last = t,q


def move_joint_goal(goal, hz, label):
    """Read actual start, plan a new path, execute and hold torque."""
    start = check_hardware()

    print(f"\n[MOVE] {label}")
    print("Start:", [round(x,3) for x in start])
    print("Goal: ", [round(x,3) for x in goal])

    if max(abs(a-b) for a,b in zip(start,goal)) < 0.25:
        print("[SKIP] Already at goal")
        return

    output = LATEST / "one_click_joint_move.json"

    command = [
        ROS_PYTHON,
        str(SCRIPTS / "plan_to_pose.py"),
        "--start-deg", *map(str,start),
        "--goal-deg", *map(str,goal),
        "--output", str(output),
        "--velocity-scaling", "0.9",
    ]

    subprocess.run(command, env=ros_environment(), check=True)

    traj = json.loads(output.read_text())
    validate_trajectory(traj)

    # Match the planner start against live feedback before motion.
    actual = check_hardware()
    if max(abs(a-b) for a,b in zip(start,actual)) > 0.3:
        raise RuntimeError("Robot moved after planning")

    ctrl.DT = 1.0 / hz

    print(f"[EXECUTE] {hz}Hz, {label}", flush=True)
    result = ctrl.execute(traj)

    if result != "complete":
        raise RuntimeError(f"Motion interrupted: {result}")

    print(f"[DONE] {label} / torque maintained")


def file_signature(files):
    result = {}
    for name in files:
        path = LATEST / name
        if path.exists():
            st = path.stat()
            result[name] = (st.st_mtime_ns, st.st_size)
        else:
            result[name] = None
    return result


def run_stage(stage, commands):
    files = STAGES[stage]
    command = commands.get(stage)

    if not isinstance(command, list) or not command:
        raise RuntimeError(
            f"No command configured for '{stage}'. "
            f"Edit {CONFIG / 'pipeline_commands.json'}"
        )

    before = file_signature(files)

    print(f"\n[STAGE] {stage}", flush=True)
    run(command)

    after = file_signature(files)

    for name in files:
        if after[name] is None:
            raise RuntimeError(
                f"{stage}: missing output {name}"
            )
        if after[name] == before[name]:
            raise RuntimeError(
                f"{stage}: output {name} was not refreshed"
            )

    print(f"[OK] Fresh {stage} outputs")


def load_verified_pose(name):
    poses = json.loads(
        (CONFIG / "robot_poses.json").read_text()
    )
    data = poses[name]

    if not data.get("verified_on_real_robot",False):
        raise RuntimeError(
            f"{name} pose is not marked as verified"
        )

    goal = data["joints_deg"]
    if len(goal) != 6 or not all(
        math.isfinite(float(x)) for x in goal
    ):
        raise RuntimeError(f"Invalid {name} pose")

    return [float(x) for x in goal]


def fresh_grasp_goal():
    """Read newly generated rank-2 IK, not previous saved goal."""
    path = LATEST / "grasp_ik_results.json"
    data = json.loads(path.read_text())

    candidates = data.get("candidate_results", [])

    valid = [
        item for item in candidates
        if item.get("rank") == 2
        and item.get("q_goal_rad") is not None
    ]

    if len(valid) != 1:
        raise RuntimeError(
            "New IK must contain exactly one rank-2 goal"
        )

    goal = valid[0]["q_goal_rad"]
    if len(goal) != 6 or not all(
        math.isfinite(float(x)) for x in goal
    ):
        raise RuntimeError("Invalid new IK joint goal")

    return [float(x) for x in goal]


def plan_grasp(goal_rad):
    run([
        PYTHON,
        str(SCRIPTS / "capture_live_piper_state.py"),
    ])

    output = LATEST / "grasp2_planned_trajectory.json"
    before = file_signature([output.name])

    subprocess.run(
        [ROS_PYTHON, str(SCRIPTS / "plan_live_grasp.py")],
        env=ros_environment(),
        check=True,
    )

    if file_signature([output.name]) == before:
        raise RuntimeError("MoveIt grasp path was not refreshed")

    traj = json.loads(output.read_text())
    validate_trajectory(traj)

    names = traj["joints"]
    ix = [names.index(n) for n in JOINTS]

    endpoint = [
        traj["trajectory"][-1]["positions_rad"][i]
        for i in ix
    ]

    mismatch = max(
        abs(math.degrees(a-b))
        for a,b in zip(endpoint,goal_rad)
    )

    if mismatch > 0.75:
        raise RuntimeError(
            f"Planned Grasp goal differs from NEW IK "
            f"by {mismatch:.3f} degrees. "
            "Old saved IK may have been reused."
        )

    return traj


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--hz", type=int, choices=[50,100], default=100
    )
    parser.add_argument(
        "--vision-only",
        action="store_true",
        help="Capture, ROI, GraspGen-X, FK and IK without robot motion",
    )
    parser.add_argument(
        "--dry-run",
        action="store_true",
        help="Check configuration only; no hardware commands",
    )
    parser.add_argument(
        "--skip-home",
        action="store_true",
        help="Skip unverified Initial/Ready movements",
    )
    args = parser.parse_args()

    poses = json.loads(
        (CONFIG / "robot_poses.json").read_text()
    )
    commands = json.loads(
        (CONFIG / "pipeline_commands.json").read_text()
    )

    if args.vision_only:
        print("\n=== GRASP PIPELINE: HOME + VISION + IK ===")
        print("Initial -> Ready movement enabled.")
        print("Final Grasp Pose execution disabled.")

        if args.skip_home:
            print("[SKIP] Initial / Ready motion")
        else:
            initial = load_verified_pose("initial")
            ready = load_verified_pose("ready")

            ctrl.piper.ConnectPort()
            time.sleep(1)
            check_hardware()

            move_joint_goal(initial, args.hz, "INITIAL")
            move_joint_goal(ready, args.hz, "READY")

        print("\n[READY] Starting RGB-D capture")

        for stage in ("camera", "roi", "inference", "fk", "ik"):
            run_stage(stage, commands)

        results = json.loads(
            (LATEST / "grasp_ik_results.json").read_text()
        )

        successful = [
            c for c in results["candidate_results"]
            if c.get("ik_success")
        ]

        print("\n=== VISION PIPELINE COMPLETE ===")
        print("IK success:", len(successful))

        for candidate in successful:
            print(
                f"Rank #{candidate['rank']} "
                f"confidence={candidate['confidence']:.3f} "
                f"travel={candidate['total_joint_travel_deg']:.1f}°"
            )

        if not successful:
            raise RuntimeError("No reachable grasp candidates")

        print("Robot motion: NONE")
        return

    # Dry-run reports incomplete configuration without moving hardware.
    if not args.dry_run and not args.skip_home:
        for pose in ("initial", "ready"):
            load_verified_pose(pose)

    for stage in STAGES:
        if not isinstance(commands.get(stage), list):
            raise RuntimeError(
                f"Missing command for {stage}"
            )

    if args.dry_run:
        print("[DRY RUN] Configuration loaded")
        print("HZ:",args.hz)
        print("Initial:", poses["initial"])
        print("Ready:", poses["ready"])
        print("Stages:", commands)
        print("No robot commands sent")
        return

    ctrl.piper.ConnectPort()
    time.sleep(1)
    check_hardware()

    print("\n=== ONE CLICK GRASP ===")

    # Initial/Ready movement is optional until poses are validated.
    if args.skip_home:
        print("[SKIP] Initial / Ready movement")
    else:
        move_joint_goal(
            load_verified_pose("initial"),
            args.hz,
            "INITIAL",
        )
        move_joint_goal(
            load_verified_pose("ready"),
            args.hz,
            "READY",
        )

    # Capture, inference and IK must all produce NEW outputs.
    for stage in ("camera","inference","ik"):
        run_stage(stage, commands)

    goal_rad = fresh_grasp_goal()
    traj = plan_grasp(goal_rad)

    # Confirm robot is still at the planning start.
    actual = check_hardware()
    names = traj["joints"]
    ix = [names.index(n) for n in JOINTS]
    planned_start = [
        math.degrees(traj["trajectory"][0]["positions_rad"][i])
        for i in ix
    ]

    if max(abs(a-b) for a,b in zip(actual,planned_start)) > 0.3:
        raise RuntimeError("Robot pose changed since planning")

    # Reuse the verified CAN position tracking controller.
    ctrl.DT = 1.0/args.hz
    print(f"\n[EXECUTE GRASP] {args.hz}Hz")
    result = ctrl.execute(traj)

    if result != "complete":
        raise RuntimeError(f"Grasp interrupted: {result}")

    print("\n[GRASP POSE REACHED]")
    print("Torque remains enabled.")
    print("No automatic gripper-close command issued.")


if __name__ == "__main__":
    try:
        main()
    except Exception as e:
        print(f"\n[PIPELINE FAILED] {e}", file=sys.stderr)
        sys.exit(1)
