#!/usr/bin/env python3
import sys
import json
import math
import copy
import argparse
import xml.etree.ElementTree as ET
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from rclpy.action import ActionClient
from tf2_ros import Buffer, TransformListener
from geometry_msgs.msg import Pose
from shape_msgs.msg import SolidPrimitive
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import (
    Constraints, PositionConstraint,
    OrientationConstraint, MoveItErrorCodes,
)

BASE = "piper_base_link"
TCP = "piper_umi_nominal_tcp"

URDF = Path.home() / (
    "piper_ros2_ws/src/piper_umi_description/urdf/piper_umi.urdf"
)


def get_camera_frame():
    root = ET.parse(URDF).getroot()
    names = [x.get("name") for x in root.findall("link")]

    for keyword in ("depth_optical", "color_optical", "optical"):
        matches = [
            name for name in names
            if keyword in name.lower() and "d435" in name.lower()
        ]
        if matches:
            return matches[0]

    raise RuntimeError("URDF에서 D435i Optical Frame을 찾지 못했습니다.")


def normalize(q):
    n = math.sqrt(sum(v * v for v in q))
    if n < 1e-12:
        raise ValueError("유효하지 않은 Quaternion")
    return [v / n for v in q]


def multiply(a, b):
    x1, y1, z1, w1 = a
    x2, y2, z2, w2 = b
    return [
        w1*x2 + x1*w2 + y1*z2 - z1*y2,
        w1*y2 - x1*z2 + y1*w2 + z1*x2,
        w1*z2 + x1*y2 - y1*x2 + z1*w2,
        w1*w2 - x1*x2 - y1*y2 - z1*z2,
    ]


def inverse(q):
    x, y, z, w = normalize(q)
    return [-x, -y, -z, w]


def rotate(q, v):
    result = multiply(multiply(q, [*v, 0.0]), inverse(q))
    return result[:3]


def compose(p1, q1, p2, q2):
    r = rotate(q1, p2)
    return (
        [p1[i] + r[i] for i in range(3)],
        normalize(multiply(q1, q2))
    )


def unpack_tf(t):
    p = t.transform.translation
    q = t.transform.rotation
    return [p.x, p.y, p.z], [q.x, q.y, q.z, q.w]


def unpack_pose(pose):
    p = pose.position
    q = pose.orientation
    return [p.x, p.y, p.z], [q.x, q.y, q.z, q.w]


def make_pose(p, q):
    msg = Pose()
    msg.position.x, msg.position.y, msg.position.z = p
    msg.orientation.x, msg.orientation.y = q[:2]
    msg.orientation.z, msg.orientation.w = q[2:]
    return msg


class Bridge(Node):
    def __init__(self):
        super().__init__("umi_pose_bridge")
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.move_client = ActionClient(self, MoveGroup, "/move_action")

    def lookup(self, target, source):
        for _ in range(100):
            rclpy.spin_once(self, timeout_sec=0.1)
            if self.buffer.can_transform(target, source, Time()):
                return unpack_tf(
                    self.buffer.lookup_transform(target, source, Time())
                )
        raise RuntimeError(f"TF 없음: {target} <- {source}")

    def create_test_pose(self, frame):
        # 현재 TCP에서 Base X 방향 +20mm 이동한 목표 생성.
        base_cam_p, base_cam_q = self.lookup(BASE, frame)
        base_tcp_p, base_tcp_q = self.lookup(BASE, TCP)

        target_p = base_tcp_p.copy()
        target_p[0] += 0.02

        delta = [
            target_p[i] - base_cam_p[i] for i in range(3)
        ]

        cam_q_inv = inverse(base_cam_q)
        cam_goal_p = rotate(cam_q_inv, delta)
        cam_goal_q = normalize(multiply(cam_q_inv, base_tcp_q))

        return {
            "frame_id": frame,
            "position": cam_goal_p,
            "orientation_xyzw": cam_goal_q,
            "source": "offline_test",
        }

    def plan(self, pose):
        goal = MoveGroup.Goal()
        req = goal.request
        req.group_name = "arm"
        req.num_planning_attempts = 10
        req.allowed_planning_time = 10.0
        req.max_velocity_scaling_factor = 0.8
        req.max_acceleration_scaling_factor = 0.8
        req.start_state.is_diff = True

        constraints = Constraints()

        pc = PositionConstraint()
        pc.header.frame_id = BASE
        pc.link_name = TCP
        pc.weight = 1.0

        sphere = SolidPrimitive()
        sphere.type = SolidPrimitive.SPHERE
        sphere.dimensions = [0.005]
        pc.constraint_region.primitives.append(sphere)
        pc.constraint_region.primitive_poses.append(pose)
        constraints.position_constraints.append(pc)

        oc = OrientationConstraint()
        oc.header.frame_id = BASE
        oc.link_name = TCP
        oc.orientation = pose.orientation
        oc.absolute_x_axis_tolerance = 0.1
        oc.absolute_y_axis_tolerance = 0.1
        oc.absolute_z_axis_tolerance = 0.1
        oc.weight = 1.0
        constraints.orientation_constraints.append(oc)

        req.goal_constraints.append(constraints)

        goal.planning_options.plan_only = True
        goal.planning_options.planning_scene_diff.is_diff = True
        goal.planning_options.planning_scene_diff.robot_state.is_diff = True

        if not self.move_client.wait_for_server(timeout_sec=10):
            raise RuntimeError("/move_action 서버 없음")

        future = self.move_client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, future)
        handle = future.result()

        if handle is None or not handle.accepted:
            raise RuntimeError("MoveIt 목표 거부")

        result_future = handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future)
        result = result_future.result().result

        if result.error_code.val != MoveItErrorCodes.SUCCESS:
            print("PLANNING FAILED:", result.error_code.val)
            return

        trajectory = result.planned_trajectory.joint_trajectory
        print("PLANNING SUCCESS")
        print("Trajectory points:", len(trajectory.points))

        if not trajectory.points:
            return

        start_map = dict(zip(
            result.trajectory_start.joint_state.name,
            result.trajectory_start.joint_state.position
        ))

        print("\nJoint displacement:")
        for i, name in enumerate(trajectory.joint_names):
            start = start_map.get(name, trajectory.points[0].positions[i])
            end = trajectory.points[-1].positions[i]
            print(
                f"  {name}: "
                f"{math.degrees(end-start):+.2f} deg"
            )

        print("\nPLAN ONLY — 실제/가상 로봇 실행 없음")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--make-test", action="store_true")
    args = parser.parse_args()

    rclpy.init()
    node = Bridge()

    try:
        if args.make_test:
            frame = get_camera_frame()
            print(json.dumps(node.create_test_pose(frame), indent=2))
            return

        data = json.load(sys.stdin)
        frame = data["frame_id"]

        base_cam_p, base_cam_q = node.lookup(BASE, frame)

        grasp_p = data["position"]
        grasp_q = normalize(data["orientation_xyzw"])

        # 임시 설정: Grasp Frame과 UMI TCP Frame 동일 가정
        goal_p, goal_q = compose(
            base_cam_p, base_cam_q,
            grasp_p, grasp_q
        )

        print("Camera Frame:", frame)
        print("Camera -> Grasp:", grasp_p)
        print("Base -> Camera:", base_cam_p)
        print("\nBase -> Target TCP:")
        print("  position:", goal_p)
        print("  quaternion:", goal_q)

        node.plan(make_pose(goal_p, goal_q))

    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
