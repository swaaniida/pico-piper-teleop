#!/usr/bin/env python3
import json
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path.home() / "piper_grasp"
PY = str(ROOT / ".venv/bin/python")
S = ROOT / "scripts"

sys.path.insert(0, str(S))
import one_click_grasp as grasp
import piper_pose_keyboard as ctrl

config = json.loads(
    (ROOT / "config/robot_poses.json").read_text()
)

ready = config["ready"]

if not ready.get("verified_on_real_robot", False):
    raise RuntimeError(
        "AS2 Mount Pose 미검증: "
        f"{ready['joints_deg']}. "
        "실제 마운트에서 관절 자세 및 간섭을 확인한 후 "
        "verified_on_real_robot을 true로 설정하세요."
    )

print("\n=== PIPER MOUNT + CAMERA ===")

ctrl.piper.ConnectPort()
time.sleep(1)

status = ctrl.piper.GetArmStatus()

if status.arm_status.arm_status != 0:
    raise RuntimeError("PiPER Arm Status is not NORMAL")

if status.arm_status.ctrl_mode != 1:
    print("[1] Requesting CAN_CTRL")
    ctrl.piper.MotionCtrl_2(0x01, 0x01, 10, 0)
    time.sleep(0.8)

if not all(ctrl.piper.GetArmEnableStatus()):
    print("[2] Enabling motors")
    subprocess.run(
        [PY, str(S / "enable_hold.py")],
        check=True,
    )
    time.sleep(1)

ctrl.ensure_can_mode()

print("[3] Planning / moving to AS2 Mount Pose")
print("Goal:", ready["joints_deg"])

# MoveIt plans from actual live joints.
# The existing executor supervises joint tracking and S/T stop.
grasp.move_joint_goal(
    [float(x) for x in ready["joints_deg"]],
    100,
    "AS2 MOUNT",
)

print("[4] Capturing RGB-D + joint state")
subprocess.run(
    [PY, str(S / "capture_with_robot_state.py")],
    check=True,
)

print("[5] Selecting object ROI")
subprocess.run(
    [PY, str(S / "select_grasp_roi.py")],
    check=True,
)



# [BBOX SAVE] Save current ROI on captured RGB.
import cv2

latest = ROOT / "captures/latest"
roi = json.loads((latest / "roi.json").read_text())

image = cv2.imread(str(latest / "color.png"))
if image is None:
    raise RuntimeError("Cannot read current color.png")

x = int(roi["x"])
y = int(roi["y"])
w = int(roi["width"])
h = int(roi["height"])

if w <= 0 or h <= 0:
    raise RuntimeError("Invalid ROI")

cv2.rectangle(
    image,
    (x, y),
    (x + w, y + h),
    (255, 0, 255),
    2,
)

output = latest / "grasp_bbox.png"
if not cv2.imwrite(str(output), image):
    raise RuntimeError("Failed to save grasp_bbox.png")

print("[SAVED]", output)

print("\n[6] A100 GraspGen-X inference")
subprocess.run(
    [PY, str(S / "infer_graspgenx_remote.py")],
    check=True,
)

print("\n[7] Camera -> PiPER Base transformation")
subprocess.run(
    [PY, str(S / "compute_captured_grasp_fk.py")],
    check=True,
)

print("\n[8] MoveIt IK for Grasp candidates")
subprocess.run(
    ["/usr/bin/python3", str(S / "check_grasp_candidates.py")],
    check=True,
)

latest = ROOT / "captures/latest"
results = json.loads(
    (latest / "grasp_ik_results.json").read_text()
)

success = [
    c for c in results["candidate_results"]
    if c.get("ik_success")
]

if not success:
    raise RuntimeError("No reachable Grasp candidates")

success.sort(key=lambda c: c["total_joint_travel_deg"])


# === SAVE TWO IK GRASP VISUALIZATIONS ===
# Only two images are rendered, using the existing GraspGen-X result.
import runpy

best_joint = min(
    success,
    key=lambda c: c["total_joint_travel_deg"]
)
best_conf = max(
    success,
    key=lambda c: c["confidence"]
)

import cv2
import numpy as np

legacy = sorted(
    (ROOT / "archive").glob(
        "legacy_scripts_*/visualize_grasp_on_rgb.py"
    )
)

if not legacy:
    raise RuntimeError("Existing grasp visualizer not found")

viz = runpy.run_path(str(legacy[-1]))

rgb = cv2.imread(str(latest / "color.png"))
if rgb is None:
    raise RuntimeError("Cannot load captured RGB")

info = json.loads(
    (latest / "camera_info.json").read_text()
)
result = json.loads(
    (latest / "grasp_result.json").read_text()
)
roi = json.loads(
    (latest / "roi.json").read_text()
)

if info["frame_id"] != result["camera_frame"]:
    raise RuntimeError("Camera frame mismatch")

K = np.asarray(info["camera_matrix"], dtype=float)
dist = np.asarray(
    info.get("distortion_coefficients", [0]*5),
    dtype=float,
)

# The existing visualizer uses OpenCV's forward projection.
# For RealSense inverse_brown_conrady, use pinhole approximation.
# This is a visualization, not a precise collision check.
model = str(info.get("distortion_model", "")).lower()
if "inverse_brown" in model:
    dist = np.zeros(5)

selection = {
    "best_ik_confidence": {
        "rank": int(best_conf["rank"]),
        "confidence": float(best_conf["confidence"]),
        "total_joint_travel_deg": float(
            best_conf["total_joint_travel_deg"]
        ),
    },
    "minimum_joint_travel": {
        "rank": int(best_joint["rank"]),
        "confidence": float(best_joint["confidence"]),
        "total_joint_travel_deg": float(
            best_joint["total_joint_travel_deg"]
        ),
    },
}

outputs = [
    ("grasp_best_ik.png", best_conf, "BEST IK CONFIDENCE"),
    ("grasp_min_joint.png", best_joint, "MINIMUM JOINT TRAVEL"),
]

for filename, candidate, label in outputs:
    image = rgb.copy()

    rank_id = int(candidate["rank"])
    grasp = result["candidates"][rank_id - 1]

    if int(grasp["rank"]) != rank_id:
        raise RuntimeError("Grasp rank mismatch")

    T = np.asarray(
        grasp["T_camera_grasp_base"],
        dtype=float,
    )

    cv2.rectangle(
        image,
        (int(roi["x"]), int(roi["y"])),
        (
            int(roi["x"] + roi["width"]),
            int(roi["y"] + roi["height"])
        ),
        (255, 0, 255),
        2,
    )

    viz["draw_grasp"](
        image,
        T,
        K,
        dist,
        rank_id,
        float(candidate["confidence"]),
    )

    text = (
        f"{label} | Rank #{rank_id} | "
        f"Travel {candidate['total_joint_travel_deg']:.1f} deg"
    )

    cv2.rectangle(
        image,
        (0, 0),
        (image.shape[1], 38),
        (25, 25, 25),
        -1,
    )

    cv2.putText(
        image,
        text,
        (8, 25),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.52,
        (255, 255, 255),
        1,
        cv2.LINE_AA,
    )

    path = latest / filename
    if not cv2.imwrite(str(path), image):
        raise RuntimeError(f"Image save failed: {path}")

    print("[SAVED]", path)

(latest / "grasp_selection.json").write_text(
    json.dumps(selection, indent=2)
)

# Remove only the old visualization files after new saves succeed.
for pattern in (
    "grasp_rank*.png",
    "grasp_rank*_overlay.png",
    "color_roi.png",
    "color_bbox.png",
):
    for old in latest.glob(pattern):
        old.unlink()
        print("[REMOVED OLD IMAGE]", old.name)

print("[VISUALIZATION COMPLETE] Two images saved.")
# === END TWO IK GRASP VISUALIZATIONS ===



print("\n========== AVAILABLE GRASPS ==========")
for c in success:
    print(
        f"#{c['rank']:2d} | "
        f"confidence={c['confidence']:.3f} | "
        f"joint travel={c['total_joint_travel_deg']:.1f} deg"
    )

best = success[0]["rank"]
print(f"\nMinimum joint travel: #{best}")

# Automatically select the IK-success candidate
# with minimum total joint travel.
rank = int(success[0]["rank"])

print("\n[AUTO SELECTION]")
print(f"IK-success candidates: {len(success)}")
print(f"Selected Grasp: #{rank}")
print(
    f"Minimum joint travel: "
    f"{success[0]['total_joint_travel_deg']:.2f} deg"
)


print("\n[9] Capturing current PiPER joints")
subprocess.run(
    [PY, str(S / "capture_live_piper_state.py")],
    check=True,
)

print(f"\n[10] MoveIt planning for Grasp #{rank}")
subprocess.run(
    [
        "/usr/bin/python3",
        str(S / "plan_live_grasp.py"),
        "--rank", str(rank),
    ],
    check=True,
)

print("\n========== GRASP PLAN READY ==========")
print("Selected rank:", rank)
print(
    "Trajectory:",
    latest / f"grasp{rank}_planned_trajectory.json"
)
print("\n[11] Executing selected Grasp Pose")

trajectory = latest / f"grasp{rank}_planned_trajectory.json"
state = latest / "robot_state_live.json"

if not trajectory.is_file() or not state.is_file():
    raise RuntimeError("Grasp trajectory or live state missing")

subprocess.run(
    [
        PY,
        "-u",
        str(S / "execute_grasp_real.py"),
        "--trajectory", str(trajectory),
        "--state", str(state),
        "--interpolation", "cubic",
        "--hz", "100",
    ],
    check=True,
)

print("\n[GRASP COMPLETE]")
print(f"Selected Grasp #{rank} reached.")
print("Motors remain enabled.")
