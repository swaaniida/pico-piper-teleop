#!/usr/bin/env python3

import sys
import json
import math
import time

import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from moveit_msgs.srv import GetPositionIK
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import Constraints, JointConstraint, MoveItErrorCodes
from geometry_msgs.msg import Pose

from pose_bridge import Bridge, BASE, TCP, compose, normalize

JOINTS = [f"piper_joint{i}" for i in range(1, 7)]


class LocalIKPlanner(Bridge):

    def __init__(self):
        super().__init__()

        self.ik_client = self.create_client(
            GetPositionIK, "/compute_ik"
        )

        self.latest_state = None

        self.state_sub = self.create_subscription(
            JointState,
            "/joint_states",
            self.state_callback,
            qos_profile_sensor_data,
        )

    def state_callback(self, msg):
        self.latest_state = msg

    def get_joint_state(self):
        deadline = time.monotonic() + 5.0

        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)

            if self.latest_state is not None:
                names = set(self.latest_state.name)

                if all(j in names for j in JOINTS):
                    return self.latest_state

        raise RuntimeError("PiPER Joint State 수신 실패")

    def compute_ik(self, pose, state):

        if not self.ik_client.wait_for_service(timeout_sec=5):
            raise RuntimeError("/compute_ik 없음")

        req = GetPositionIK.Request()

        ik = req.ik_request
        ik.group_name = "arm"
        ik.ik_link_name = TCP
        ik.robot_state.joint_state = state
        ik.avoid_collisions = True
        ik.timeout.sec = 2

        ik.pose_stamped.header.frame_id = BASE
        ik.pose_stamped.pose = pose

        future = self.ik_client.call_async(req)

        rclpy.spin_until_future_complete(
            self, future, timeout_sec=5.0
        )

        if not future.done() or future.result() is None:
            raise RuntimeError("IK Timeout")

        result = future.result()

        if result.error_code.val != MoveItErrorCodes.SUCCESS:
            raise RuntimeError(
                f"IK Failed: {result.error_code.val}"
            )

        return dict(zip(
            result.solution.joint_state.name,
            result.solution.joint_state.position,
        ))

    def plan_joint_goal(self, q_goal, state):

        if not self.move_client.wait_for_server(timeout_sec=5):
            raise RuntimeError("/move_action 없음")

        goal = MoveGroup.Goal()
        req = goal.request

        req.group_name = "arm"
        req.allowed_planning_time = 5.0
        req.num_planning_attempts = 1

        req.max_velocity_scaling_factor = 0.8
        req.max_acceleration_scaling_factor = 0.8

        # IK 계산에 사용한 동일한 관절 상태에서 계획 시작
        req.start_state.joint_state = state
        req.start_state.is_diff = False

        constraints = Constraints()

        for name in JOINTS:
            jc = JointConstraint()
            jc.joint_name = name
            jc.position = float(q_goal[name])
            jc.tolerance_above = math.radians(0.5)
            jc.tolerance_below = math.radians(0.5)
            jc.weight = 1.0
            constraints.joint_constraints.append(jc)

        req.goal_constraints = [constraints]

        # 경로 전체에 적용되는 절대 관절각 제한 없음
        # req.path_constraints는 비워 둠

        goal.planning_options.plan_only = True
        goal.planning_options.planning_scene_diff.is_diff = True
        goal.planning_options.planning_scene_diff.robot_state.is_diff = True

        future = self.move_client.send_goal_async(goal)
        rclpy.spin_until_future_complete(
            self, future, timeout_sec=10.0
        )

        if not future.done() or future.result() is None:
            raise RuntimeError("Planning Goal Timeout")

        handle = future.result()

        if not handle.accepted:
            raise RuntimeError("Planning Goal 거부")

        result_future = handle.get_result_async()
        rclpy.spin_until_future_complete(
            self, result_future, timeout_sec=15.0
        )

        if not result_future.done() or result_future.result() is None:
            raise RuntimeError("Planning Result Timeout")

        result = result_future.result().result

        if result.error_code.val != MoveItErrorCodes.SUCCESS:
            raise RuntimeError(
                f"Planning Failed: {result.error_code.val}"
            )

        traj = result.planned_trajectory.joint_trajectory

        if not traj.points:
            raise RuntimeError("빈 Trajectory")

        print("\n=== PLANNING SUCCESS ===")
        print("Trajectory points:", len(traj.points))

        current = dict(zip(state.name, state.position))

        print("\n=== JOINT MOTION ===")

        for i, name in enumerate(traj.joint_names):
            positions = [current[name]] + [
                point.positions[i] for point in traj.points
            ]

            delta = math.degrees(
                positions[-1] - positions[0]
            )

            travel = math.degrees(sum(
                abs(b - a)
                for a, b in zip(positions[:-1], positions[1:])
            ))

            print(
                f"{name}: Delta={delta:+.2f}°, "
                f"Travel={travel:.2f}°"
            )

        print("\nPLAN ONLY: 실제/가상 로봇 실행 없음")
        return traj


def main():

    data = json.load(sys.stdin)

    rclpy.init()
    node = LocalIKPlanner()

    try:
        state = node.get_joint_state()

        p_bc, q_bc = node.lookup(
            BASE, data["frame_id"]
        )

        p_cg = data["position"]
        q_cg = normalize(data["orientation_xyzw"])

        p_goal, q_goal = compose(
            p_bc, q_bc, p_cg, q_cg
        )

        pose = Pose()
        pose.position.x = p_goal[0]
        pose.position.y = p_goal[1]
        pose.position.z = p_goal[2]

        pose.orientation.x = q_goal[0]
        pose.orientation.y = q_goal[1]
        pose.orientation.z = q_goal[2]
        pose.orientation.w = q_goal[3]

        print("Target TCP:", p_goal)

        q_target = node.compute_ik(pose, state)

        current = dict(zip(
            state.name, state.position
        ))

        print("\n=== LOCAL IK ===")

        for name in JOINTS:
            delta = math.degrees(
                q_target[name] - current[name]
            )
            print(f"{name}: {delta:+.2f}°")

        node.plan_joint_goal(q_target, state)

    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
