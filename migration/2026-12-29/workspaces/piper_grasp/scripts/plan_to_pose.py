#!/usr/bin/env python3
"""MoveIt joint-space planner. No hardware commands."""

import argparse
import json
import math
import os
import time
import xml.etree.ElementTree as ET
from pathlib import Path

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from moveit_msgs.srv import GetMotionPlan
from moveit_msgs.msg import Constraints, JointConstraint

JOINTS = [f"piper_joint{i}" for i in range(1, 7)]


def find_group():
    override = os.environ.get("PIPER_MOVE_GROUP")
    if override:
        return override

    root = Path.home() / "piper_ros2_ws/src/piper_umi_moveit_config"
    candidates = []

    for path in root.rglob("*.srdf"):
        xml = ET.parse(path).getroot()

        for group in xml.findall("group"):
            name = group.get("name")
            joints = {j.get("name") for j in group.findall("joint")}
            has_chain = group.find("chain") is not None

            if set(JOINTS).issubset(joints):
                return name

            if has_chain and "arm" in name.lower():
                candidates.append(name)

    if candidates:
        return candidates[0]

    raise RuntimeError(
        "MoveIt arm group not found. "
        "Set environment variable PIPER_MOVE_GROUP."
    )


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--start-deg", nargs=6, type=float, required=True)
    parser.add_argument("--goal-deg", nargs=6, type=float, required=True)
    parser.add_argument("--output", required=True)
    parser.add_argument(
        "--velocity-scaling",
        type=float,
        default=0.1,
    )
    args = parser.parse_args()

    group = find_group()
    print("MoveIt group:", group, flush=True)

    rclpy.init()
    node = Node("piper_pose_planner")

    try:
        client = node.create_client(
            GetMotionPlan, "/plan_kinematic_path"
        )

        if not client.wait_for_service(timeout_sec=10):
            raise RuntimeError(
                "/plan_kinematic_path unavailable. "
                "Start MoveIt demo.launch.py."
            )

        req = GetMotionPlan.Request()
        motion = req.motion_plan_request

        motion.group_name = group
        motion.num_planning_attempts = 5
        motion.allowed_planning_time = 10.0
        motion.max_velocity_scaling_factor = args.velocity_scaling
        motion.max_acceleration_scaling_factor = 0.1

        motion.start_state.is_diff = False
        motion.start_state.joint_state = JointState()
        motion.start_state.joint_state.name = JOINTS
        motion.start_state.joint_state.position = [
            math.radians(v) for v in args.start_deg
        ]

        goal = Constraints()

        for name, angle in zip(JOINTS, args.goal_deg):
            jc = JointConstraint()
            jc.joint_name = name
            jc.position = math.radians(angle)
            jc.tolerance_above = math.radians(0.5)
            jc.tolerance_below = math.radians(0.5)
            jc.weight = 1.0
            goal.joint_constraints.append(jc)

        motion.goal_constraints = [goal]

        future = client.call_async(req)
        rclpy.spin_until_future_complete(
            node, future, timeout_sec=15
        )

        if not future.done() or future.result() is None:
            raise RuntimeError("MoveIt planning timeout")

        response = future.result().motion_plan_response

        if response.error_code.val != 1:
            raise RuntimeError(
                f"MoveIt planning failed: {response.error_code.val}"
            )

        jt = response.trajectory.joint_trajectory

        if set(jt.joint_names) != set(JOINTS):
            raise RuntimeError(
                f"Unexpected trajectory joints: {jt.joint_names}"
            )

        points = []

        for p in jt.points:
            points.append({
                "time_s": (
                    p.time_from_start.sec
                    + p.time_from_start.nanosec * 1e-9
                ),
                "positions_rad": list(p.positions),
            })

        if len(points) < 2:
            raise RuntimeError("Trajectory too short")

        data = {
            "joints": list(jt.joint_names),
            "start_deg": args.start_deg,
            "goal_deg": args.goal_deg,
            "trajectory": points,
            "duration_s": points[-1]["time_s"],
            "created_at": time.time(),
        }

        Path(args.output).write_text(
            json.dumps(data, indent=2)
        )

        print(
            f"Planning success: {len(points)} points, "
            f"{points[-1]['time_s']:.2f}s",
            flush=True,
        )

    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
