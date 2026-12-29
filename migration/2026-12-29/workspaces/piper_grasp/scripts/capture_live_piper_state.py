#!/usr/bin/env python3

import json
import math
import time
from pathlib import Path

from piper_sdk import C_PiperInterface_V2


ROOT = Path.home() / "piper_grasp/captures/latest"
JOINTS = [f"piper_joint{i}" for i in range(1, 7)]


def read_joints(piper):
    fb = piper.GetArmJointMsgs()

    if fb.Hz <= 0:
        raise RuntimeError("Joint feedback unavailable")

    age = time.time() - fb.time_stamp

    if age < -0.1 or age > 0.5:
        raise RuntimeError(
            f"Invalid feedback age: {age:.3f}s"
        )

    s = fb.joint_state

    return [
        s.joint_1 / 1000.0,
        s.joint_2 / 1000.0,
        s.joint_3 / 1000.0,
        s.joint_4 / 1000.0,
        s.joint_5 / 1000.0,
        s.joint_6 / 1000.0,
    ]


def main():
    piper = C_PiperInterface_V2(
        can_name="piper_can",
        judge_flag=False,
    )

    piper.ConnectPort()
    time.sleep(1)

    status = piper.GetArmStatus()

    if status.Hz <= 0:
        raise RuntimeError("Arm status unavailable")

    if status.arm_status.arm_status != 0:
        raise RuntimeError(
            f"Arm not NORMAL: {status.arm_status.arm_status}"
        )

    samples = []

    for _ in range(20):
        samples.append(read_joints(piper))
        time.sleep(0.025)

    q = samples[-1]

    max_drift = max(
        abs(sample[i] - samples[0][i])
        for sample in samples
        for i in range(6)
    )

    print("\n=== LIVE PIPER STATE ===")
    print("Control mode:", status.arm_status.ctrl_mode)
    print("Motor enabled:", piper.GetArmEnableStatus())
    print("Current joints (deg):", [round(x, 3) for x in q])
    print(f"Maximum observed drift: {max_drift:.4f}°")

    if max_drift > 0.1:
        raise RuntimeError(
            "Robot is moving. State capture aborted."
        )

    result = {
        "joint_names": JOINTS,
        "q_capture_estimated_rad": [
            math.radians(x) for x in q
        ],
        "q_capture_deg": q,
        "source": "live_piper_sdk",
        "capture_time": time.time(),
    }

    ROOT.mkdir(parents=True, exist_ok=True)

    output = ROOT / "robot_state_live.json"

    output.write_text(
        json.dumps(result, indent=2),
        encoding="utf-8",
    )

    print("Saved:", output)
    print("No robot commands sent.")


if __name__ == "__main__":
    main()
