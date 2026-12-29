#!/usr/bin/env python3
"""Plan from captured real PiPER joints to a saved GraspGen-X IK solution.

PLAN ONLY. No FollowJointTrajectory, CAN, or motor commands.
The grasp-to-TCP alignment is still provisional.
"""

import argparse
import json
import math
from pathlib import Path

import rclpy
from sensor_msgs.msg import JointState

from plan_local_ik import LocalIKPlanner, JOINTS

ROOT = Path.home() / "piper_grasp/captures/latest"
parser = argparse.ArgumentParser()
parser.add_argument("--rank", type=int, required=True)
args = parser.parse_args()
RANK = args.rank

# Existing MoveIt configuration:
# max velocity: 5 deg/s, planning velocity scaling: 0.8
CONFIGURED_MAX_SPEED_DEG_S = 5.0 * 0.8


def load_json(name):
    return json.loads((ROOT / name).read_text())


def seconds(duration):
    return duration.sec + duration.nanosec * 1e-9


def main():
    captured = load_json("robot_state_live.json")
    results = load_json("grasp_ik_results.json")

    if not results.get("is_provisional_tcp_alignment"):
        raise RuntimeError("Unexpected TCP alignment metadata")

    candidates = {
        int(item["rank"]): item
        for item in results["candidate_results"]
    }

    selected = candidates[RANK]

    if not selected["ik_success"]:
        raise RuntimeError(f"Grasp #{RANK}: IK failed")

    q_start_map = dict(zip(
        captured["joint_names"],
        captured["q_capture_estimated_rad"],
    ))

    q_goal_map = selected["q_goal_rad"]

    if not all(
        name in q_start_map and name in q_goal_map
        for name in JOINTS
    ):
        raise RuntimeError("Joint names do not match")

    start = JointState()
    start.name = JOINTS + [
        "piper_gripper_joint1",
        "piper_gripper_joint2",
    ]
    start.position = [
        float(q_start_map[name])
        for name in JOINTS
    ] + [0.0168, -0.0168]

    print("\n=== PLANNING REQUEST ===")
    print(f"Grasp candidate: #{RANK}")
    print(f"Confidence: {selected['confidence']:.4f}")
    print("Start: Actual captured PiPER joint angles")
    print("Goal: Saved Local IK solution")
    print("TCP alignment: PROVISIONAL")
    print("Robot motion: DISABLED")

    print("\n=== START -> GOAL ===")
    for name in JOINTS:
        a = math.degrees(q_start_map[name])
        b = math.degrees(q_goal_map[name])
        print(
            f"{name}: {a:+8.2f}° -> {b:+8.2f}°"
            f"  (Delta {b-a:+8.2f}°)"
        )

    rclpy.init()
    node = LocalIKPlanner()

    try:
        # Existing function sends a MoveGroup plan_only=True goal.
        # Explicit start_state is the recorded real robot pose.
        trajectory = node.plan_joint_goal(
            q_goal_map,
            start,
        )

        names = list(trajectory.joint_names)
        points = list(trajectory.points)

        if set(names) != set(JOINTS):
            raise RuntimeError(f"Unexpected planned joints: {names}")

        if len(points) < 2:
            raise RuntimeError("Trajectory contains fewer than two points")

        print("\n=== TRAJECTORY ANALYSIS ===")

        duration = seconds(points[-1].time_from_start)
        print(f"Points: {len(points)}")
        print(f"Duration: {duration:.2f} s")

        t_previous = -1.0

        for point in points:
            t = seconds(point.time_from_start)
            if t <= t_previous:
                raise RuntimeError("Non-increasing trajectory timestamps")
            t_previous = t

        report = {
            "candidate_rank": RANK,
            "confidence": selected["confidence"],
            "start_source": "captured_real_piper_joints",
            "goal_source": "local_ik_from_provisional_tcp",
            "plan_only": True,
            "duration_s": duration,
            "trajectory_points": len(points),
            "joints": {},
            "trajectory": [],
        }

        for point in points:
            report["trajectory"].append({
                "time_s": seconds(point.time_from_start),
                "positions_rad": list(point.positions),
                "velocities_rad_s": list(point.velocities),
                "accelerations_rad_s2": list(point.accelerations),
            })

        for i, name in enumerate(names):
            values = [
                float(q_start_map[name])
            ] + [
                float(point.positions[i])
                for point in points
            ]

            travel = sum(
                abs(b - a)
                for a, b in zip(values[:-1], values[1:])
            )

            delta = values[-1] - values[0]

            max_commanded_velocity = max(
                (
                    abs(point.velocities[i])
                    for point in points
                    if len(point.velocities) == len(names)
                ),
                default=0.0,
            )

            max_segment_velocity = 0.0
            previous_q = values[0]
            previous_t = 0.0

            for point in points:
                t = seconds(point.time_from_start)
                q = float(point.positions[i])
                dt = t - previous_t

                if dt > 0:
                    max_segment_velocity = max(
                        max_segment_velocity,
                        abs(q - previous_q) / dt,
                    )

                previous_q = q
                previous_t = t

            report["joints"][name] = {
                "delta_deg": math.degrees(delta),
                "travel_deg": math.degrees(travel),
                "max_commanded_speed_deg_s": math.degrees(
                    max_commanded_velocity
                ),
                "max_segment_speed_deg_s": math.degrees(
                    max_segment_velocity
                ),
            }

            print(
                f"{name}: "
                f"Delta={math.degrees(delta):+7.2f}°  "
                f"Travel={math.degrees(travel):7.2f}°  "
                f"MaxCmdVel={math.degrees(max_commanded_velocity):6.2f}°/s  "
                f"MaxSegVel={math.degrees(max_segment_velocity):6.2f}°/s"
            )

        # A small wrist pitch angle can indicate one class of
        # wrist singularity; it is NOT a complete Jacobian check.
        if "piper_joint5" in names:
            j5_idx = names.index("piper_joint5")
            min_abs_j5 = min(
                abs(math.degrees(point.positions[j5_idx]))
                for point in points
            )

            print(
                f"\nMinimum |J5| along sampled trajectory: "
                f"{min_abs_j5:.2f}°"
            )
            print(
                "Note: J5 alone does not diagnose all singularities."
            )
            report["min_abs_j5_deg"] = min_abs_j5

        print("\n=== SPEED CHECK ===")

        over_limit = [
            name
            for name, v in report["joints"].items()
            if (
                v["max_commanded_speed_deg_s"]
                > CONFIGURED_MAX_SPEED_DEG_S + 0.05
            )
        ]

        if over_limit:
            print("WARNING: Commanded velocity exceeds expected limit:", over_limit)
        else:
            print(
                f"Commanded velocities within expected "
                f"{CONFIGURED_MAX_SPEED_DEG_S:.2f}°/s limit"
            )

        path = ROOT / f"grasp{RANK}_planned_trajectory.json"
        path.write_text(
            json.dumps(report, indent=2),
            encoding="utf-8",
        )

        print("\nSaved:", path)
        print("Actual PiPER moved: NO")
        print("Virtual PiPER moved: NO")

    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
