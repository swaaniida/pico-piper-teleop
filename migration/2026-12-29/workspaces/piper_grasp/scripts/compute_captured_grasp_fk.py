#!/usr/bin/env python3
"""Captured PiPER joints + GraspGen-X result -> base-frame grasp pose.

Uses read-only MoveIt FK. Does NOT command robot motion.
Output is still Franka UMI grasp BASE, not PiPER TCP goal.
"""
import json
import math
from pathlib import Path

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from sensor_msgs.msg import JointState
from moveit_msgs.srv import GetPositionFK
from moveit_msgs.msg import RobotState

ROOT = Path.home() / "piper_grasp/captures/latest"

BASE = "piper_base_link"
CAMERA = "wrist_d435i_color_optical_frame"
TCP = "piper_umi_nominal_tcp"

JOINTS = [f"piper_joint{i}" for i in range(1, 7)]


def pose_matrix(pose):
    p = pose.position
    q = pose.orientation

    x, y, z, w = q.x, q.y, q.z, q.w

    n = math.sqrt(x*x + y*y + z*z + w*w)
    if n < 1e-9:
        raise RuntimeError("Invalid FK quaternion")

    x, y, z, w = x/n, y/n, z/n, w/n

    R = np.array([
        [1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
        [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
        [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)],
    ])

    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = [p.x, p.y, p.z]

    return T


def inverse(T):
    result = np.eye(4)
    result[:3, :3] = T[:3, :3].T
    result[:3, 3] = -T[:3, :3].T @ T[:3, 3]
    return result


def validate_transform(T):
    if T.shape != (4, 4) or not np.isfinite(T).all():
        raise RuntimeError("Invalid 4x4 transform")

    R = T[:3, :3]

    if not np.allclose(R.T @ R, np.eye(3), atol=0.003):
        raise RuntimeError("Grasp rotation is not orthogonal")

    if not np.isclose(np.linalg.det(R), 1.0, atol=0.003):
        raise RuntimeError("Grasp rotation determinant invalid")

    if not np.allclose(T[3], [0, 0, 0, 1], atol=1e-5):
        raise RuntimeError("Invalid homogeneous matrix")


def main():
    state_data = json.loads((ROOT / "robot_state.json").read_text())
    grasp_data = json.loads((ROOT / "grasp_result.json").read_text())
    camera_info = json.loads((ROOT / "camera_info.json").read_text())

    if grasp_data["camera_frame"] != CAMERA:
        raise RuntimeError("Grasp frame mismatch")

    if camera_info["frame_id"] != CAMERA:
        raise RuntimeError("Camera frame mismatch")

    names = state_data["joint_names"]
    angles = state_data["q_capture_estimated_rad"]

    q = dict(zip(names, angles))

    if set(q) != set(JOINTS):
        raise RuntimeError("Captured arm joint names mismatch")

    if state_data["max_joint_change_deg"] > 0.2:
        raise RuntimeError("Arm moved during capture")

    best = grasp_data["candidates"][0]

    T_camera_grasp = np.asarray(
        best["T_camera_grasp_base"], dtype=np.float64
    )
    validate_transform(T_camera_grasp)

    rclpy.init()
    node = Node("captured_grasp_fk")

    try:
        client = node.create_client(GetPositionFK, "/compute_fk")

        if not client.wait_for_service(timeout_sec=10):
            raise RuntimeError("MoveIt /compute_fk not available")

        req = GetPositionFK.Request()
        req.header.frame_id = BASE
        req.fk_link_names = [CAMERA, TCP]

        # Arm: actual captured joints.
        # Gripper: fixed nominal opening from the virtual model.
        # Gripper position doesn't affect the requested camera/TCP links.
        js = JointState()
        js.name = JOINTS + [
            "piper_gripper_joint1",
            "piper_gripper_joint2",
        ]
        js.position = [float(q[name]) for name in JOINTS] + [
            0.0168, -0.0168
        ]

        req.robot_state = RobotState()
        req.robot_state.joint_state = js
        req.robot_state.is_diff = False

        future = client.call_async(req)
        rclpy.spin_until_future_complete(
            node, future, timeout_sec=15
        )

        if not future.done() or future.result() is None:
            raise RuntimeError("FK service timeout")

        response = future.result()

        if response.error_code.val != 1:
            raise RuntimeError(
                f"FK error code: {response.error_code.val}"
            )

        calculated = {}

        for name, ps in zip(
            response.fk_link_names,
            response.pose_stamped
        ):
            calculated[name] = pose_matrix(ps.pose)

        if CAMERA not in calculated or TCP not in calculated:
            raise RuntimeError(
                f"FK links missing: {list(calculated)}"
            )

        T_base_camera = calculated[CAMERA]
        T_base_tcp = calculated[TCP]

        T_base_grasp = T_base_camera @ T_camera_grasp
        T_camera_tcp_fk = inverse(T_base_camera) @ T_base_tcp

        # CAD nominal camera -> current TCP, provided previously.
        T_camera_tcp_cad = np.array([
            [0.000000, -1.000000,  0.000000,  0.032563],
            [0.866025,  0.000000, -0.500000, -0.019511],
            [0.500000,  0.000000,  0.866025,  0.167350],
            [0,         0,         0,         1],
        ])

        relative_error = (
            inverse(T_camera_tcp_cad) @ T_camera_tcp_fk
        )

        translation_error_mm = (
            np.linalg.norm(relative_error[:3, 3]) * 1000
        )

        angle_error_deg = math.degrees(
            math.acos(np.clip(
                (np.trace(relative_error[:3, :3])-1)/2,
                -1.0, 1.0
            ))
        )

        np.set_printoptions(
            precision=6, suppress=True, linewidth=120
        )

        print("\n=== CAPTURED REAL ARM JOINTS ===")
        for name in JOINTS:
            print(
                f"{name}: {math.degrees(q[name]):+.3f} deg"
            )

        print("\n=== T_base_camera(q_capture) ===")
        print(T_base_camera)

        print("\n=== T_base_grasp_base ===")
        print(T_base_grasp)

        print("\n=== T_camera_tcp FROM MOVEIT FK ===")
        print(T_camera_tcp_fk)

        print("\n=== CAD vs URDF/FK CONSISTENCY ===")
        print(
            f"Translation difference: "
            f"{translation_error_mm:.3f} mm"
        )
        print(
            f"Rotation difference: "
            f"{angle_error_deg:.3f} deg"
        )

        output = {
            "source": "captured_robot_state_and_graspgenx",
            "camera_frame": CAMERA,
            "base_frame": BASE,
            "grasp_frame": "franka_umi_gripper_base",
            "confidence": float(best["confidence"]),
            "T_base_camera_at_capture": T_base_camera.tolist(),
            "T_base_tcp_at_capture": T_base_tcp.tolist(),
            "T_camera_tcp_from_fk": T_camera_tcp_fk.tolist(),
            "T_base_grasp_base": T_base_grasp.tolist(),
            "cad_fk_translation_difference_mm": translation_error_mm,
            "cad_fk_rotation_difference_deg": angle_error_deg,
            "is_piper_tcp_goal": False,
        }

        path = ROOT / "grasp_base_frame.json"
        path.write_text(
            json.dumps(output, indent=2),
            encoding="utf-8"
        )

        print("\nSaved:", path)
        print("Robot motion: NONE")

    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
