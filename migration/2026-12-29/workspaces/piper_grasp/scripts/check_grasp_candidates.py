#!/usr/bin/env python3
"""Read-only Local IK test for captured GraspGen-X candidates.

IMPORTANT:
The grasp-base -> PiPER TCP transform is PROVISIONAL.
No trajectory execution and no hardware commands.
"""
import json
import math
from pathlib import Path

import numpy as np
import rclpy

from rclpy.node import Node
from sensor_msgs.msg import JointState
from geometry_msgs.msg import Pose
from moveit_msgs.srv import GetPositionIK
from moveit_msgs.msg import MoveItErrorCodes

ROOT = Path.home() / "piper_grasp/captures/latest"

JOINTS = [f"piper_joint{i}" for i in range(1, 7)]
BASE = "piper_base_link"
TCP = "piper_umi_nominal_tcp"


def quaternion_from_matrix(R):
    """Rotation matrix -> quaternion xyzw."""
    q = np.empty(4)
    t = np.trace(R)

    if t > 0:
        s = math.sqrt(t + 1.0) * 2
        q[3] = 0.25 * s
        q[0] = (R[2, 1] - R[1, 2]) / s
        q[1] = (R[0, 2] - R[2, 0]) / s
        q[2] = (R[1, 0] - R[0, 1]) / s
    else:
        i = int(np.argmax(np.diag(R)))
        j = (i + 1) % 3
        k = (i + 2) % 3

        s = math.sqrt(max(
            0.0, 1.0 + R[i, i] - R[j, j] - R[k, k]
        )) * 2

        if s < 1e-10:
            raise ValueError("Invalid rotation matrix")

        q[i] = 0.25 * s
        q[3] = (R[k, j] - R[j, k]) / s
        q[j] = (R[j, i] + R[i, j]) / s
        q[k] = (R[k, i] + R[i, k]) / s

    q /= np.linalg.norm(q)
    return q


def pose_from_matrix(T):
    pose = Pose()

    pose.position.x = float(T[0, 3])
    pose.position.y = float(T[1, 3])
    pose.position.z = float(T[2, 3])

    q = quaternion_from_matrix(T[:3, :3])

    pose.orientation.x = float(q[0])
    pose.orientation.y = float(q[1])
    pose.orientation.z = float(q[2])
    pose.orientation.w = float(q[3])

    return pose


def main():
    frame_data = json.loads(
        (ROOT / "grasp_base_frame.json").read_text()
    )

    grasp_data = json.loads(
        (ROOT / "grasp_result.json").read_text()
    )

    state_data = json.loads(
        (ROOT / "robot_state.json").read_text()
    )

    if frame_data.get("camera_frame") != grasp_data.get("camera_frame"):
        raise RuntimeError("Camera frame mismatch")

    if frame_data.get("is_piper_tcp_goal") is not False:
        raise RuntimeError("Unexpected frame_data convention")

    if state_data["max_joint_change_deg"] > 0.2:
        raise RuntimeError("Captured arm was moving")

    q_seed = dict(zip(
        state_data["joint_names"],
        state_data["q_capture_estimated_rad"],
    ))

    if set(q_seed) != set(JOINTS):
        raise RuntimeError("Captured joints mismatch")

    T_base_camera = np.asarray(
        frame_data["T_base_camera_at_capture"],
        dtype=np.float64,
    )

    # PROVISIONAL: official Franka UMI fingertip +Z 177 mm.
    # This assumes its axes correspond to the actual PiPER TCP.
    T_grasp_tcp = np.eye(4)
    T_grasp_tcp[2, 3] = 0.177

    rclpy.init()
    node = Node("check_captured_grasp_candidates")

    output = []

    try:
        client = node.create_client(
            GetPositionIK, "/compute_ik"
        )

        if not client.wait_for_service(timeout_sec=10):
            raise RuntimeError("/compute_ik unavailable")

        candidates = grasp_data["candidates"][:20]

        print("=== CAPTURED GRASP LOCAL IK ===")
        print("Base:", BASE)
        print("TCP:", TCP)
        print("Candidates:", len(candidates))
        print("Grasp -> TCP: provisional +Z 0.177 m")
        print("Robot execution: DISABLED\n")

        for candidate in candidates:
            rank = candidate["rank"]

            T_camera_grasp = np.asarray(
                candidate["T_camera_grasp_base"],
                dtype=np.float64,
            )

            T_base_tcp = (
                T_base_camera
                @ T_camera_grasp
                @ T_grasp_tcp
            )

            req = GetPositionIK.Request()
            ik = req.ik_request

            ik.group_name = "arm"
            ik.ik_link_name = TCP
            ik.avoid_collisions = True

            ik.timeout.sec = 1

            ik.robot_state.joint_state = JointState(
                name=JOINTS + [
                    "piper_gripper_joint1",
                    "piper_gripper_joint2",
                ],
                position=[
                    float(q_seed[name]) for name in JOINTS
                ] + [0.0168, -0.0168],
            )

            ik.pose_stamped.header.frame_id = BASE
            ik.pose_stamped.pose = pose_from_matrix(T_base_tcp)

            future = client.call_async(req)

            rclpy.spin_until_future_complete(
                node, future, timeout_sec=3
            )

            record = {
                "rank": rank,
                "confidence": candidate["confidence"],
                "T_base_tcp_goal_provisional": T_base_tcp.tolist(),
                "ik_success": False,
            }

            if not future.done() or future.result() is None:
                print(f"#{rank}: TIMEOUT")
                output.append(record)
                continue

            result = future.result()

            if result.error_code.val != MoveItErrorCodes.SUCCESS:
                record["error_code"] = int(result.error_code.val)
                print(
                    f"#{rank}: IK FAIL "
                    f"(code {result.error_code.val})"
                )
                output.append(record)
                continue

            solved = dict(zip(
                result.solution.joint_state.name,
                result.solution.joint_state.position,
            ))

            deltas = [
                math.degrees(
                    solved[name] - q_seed[name]
                )
                for name in JOINTS
            ]

            total = sum(abs(x) for x in deltas)

            record.update({
                "ik_success": True,
                "q_goal_rad": {
                    name: float(solved[name])
                    for name in JOINTS
                },
                "joint_delta_deg": deltas,
                "total_joint_travel_deg": total,
            })

            print(
                f"#{rank}: IK SUCCESS | "
                f"confidence={candidate['confidence']:.3f} | "
                f"joint travel={total:.1f}°"
            )

            output.append(record)

        results = {
            "is_provisional_tcp_alignment": True,
            "is_safe_to_execute_on_real_robot": False,
            "planning_scene_environment_verified": False,
            "candidate_results": output,
        }

        path = ROOT / "grasp_ik_results.json"

        path.write_text(
            json.dumps(results, indent=2),
            encoding="utf-8",
        )

        successful = [
            x for x in output if x["ik_success"]
        ]

        print("\n=== SUMMARY ===")
        print(
            f"IK success: {len(successful)}/{len(output)}"
        )

        if successful:
            best = min(
                successful,
                key=lambda x: x["total_joint_travel_deg"],
            )

            print(
                "Minimum joint travel candidate:",
                f"#{best['rank']}",
            )

            print(
                "Joint travel:",
                f"{best['total_joint_travel_deg']:.2f}°",
            )

        print("\nSaved:", path)
        print("Physical robot motion: NONE")

    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
