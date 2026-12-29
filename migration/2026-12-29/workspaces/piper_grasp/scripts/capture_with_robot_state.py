#!/usr/bin/env python3
import json
import math
import sys
import time
from datetime import datetime
from pathlib import Path

from piper_sdk import C_PiperInterface_V2
from capture_d435i import capture

OUT = Path.home() / "piper_grasp/captures/latest"

piper = C_PiperInterface_V2(
    can_name="piper_can",
    judge_flag=False,
)

piper.ConnectPort()
time.sleep(1)


def read_joints():
    feedback = piper.GetArmJointMsgs()

    if feedback.Hz <= 0:
        raise RuntimeError("PiPER 관절 피드백 없음")

    if time.time() - feedback.time_stamp > 0.5:
        raise RuntimeError("PiPER 관절 피드백이 오래됨")

    s = feedback.joint_state

    raw = [
        s.joint_1, s.joint_2, s.joint_3,
        s.joint_4, s.joint_5, s.joint_6,
    ]

    # PiPER SDK joint 값: 0.001 degree 단위
    degrees = [v / 1000.0 for v in raw]
    radians = [math.radians(v) for v in degrees]

    return degrees, radians


print("[1/3] 촬영 전 Joint State 확인")
q_before_deg, q_before_rad = read_joints()

print("Joint angles (deg):", q_before_deg)

print("[2/3] RGB-D 촬영")
capture(OUT)

print("[3/3] 촬영 후 Joint State 확인")
q_after_deg, q_after_rad = read_joints()

max_change = max(
    abs(a - b)
    for a, b in zip(q_before_deg, q_after_deg)
)

print("Maximum joint change:", max_change, "deg")

if max_change > 0.2:
    raise RuntimeError(
        "촬영 중 팔이 움직였습니다. "
        "촬영 시점의 정확한 FK를 확정할 수 없습니다."
    )

data = {
    "timestamp": datetime.now().astimezone().isoformat(),
    "joint_names": [
        f"piper_joint{i}" for i in range(1, 7)
    ],
    "q_before_rad": q_before_rad,
    "q_after_rad": q_after_rad,
    "q_capture_estimated_rad": [
        (a + b) / 2
        for a, b in zip(q_before_rad, q_after_rad)
    ],
    "max_joint_change_deg": max_change,
    "camera_frame": "wrist_d435i_color_optical_frame",
    "note": (
        "Stationary-arm joint snapshot around RGB-D capture. "
        "Not hardware-synchronized."
    ),
}

(OUT / "robot_state.json").write_text(
    json.dumps(data, indent=2),
    encoding="utf-8",
)

print("\n=== RGB-D + ROBOT STATE SAVED ===")
print("Output:", OUT)
