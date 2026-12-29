#!/usr/bin/env python3
import time
from piper_sdk import C_PiperInterface_V2

p = C_PiperInterface_V2(
    can_name="piper_can",
    judge_flag=False,
)

p.ConnectPort()
time.sleep(1)


def joints():
    fb = p.GetArmJointMsgs()
    if fb.Hz <= 0 or time.time() - fb.time_stamp > 0.5:
        raise RuntimeError("Joint feedback unavailable")

    s = fb.joint_state
    return [
        x / 1000.0 for x in (
            s.joint_1, s.joint_2, s.joint_3,
            s.joint_4, s.joint_5, s.joint_6,
        )
    ]


def show(label):
    status = p.GetArmStatus()
    q = joints()

    print(f"\n=== {label} ===")
    print(status)
    print("Joints:", [round(x, 3) for x in q])
    print("Enabled:", p.GetArmEnableStatus())

    return status, q


status, initial = show("BEFORE RESET")

if status.arm_status.arm_status != 0:
    raise RuntimeError(
        "Arm reports a non-normal status. "
        "Recovery aborted."
    )

if not all(p.GetArmEnableStatus()):
    raise RuntimeError(
        "Not all motors are enabled. "
        "Recovery aborted."
    )

print("\n[WARNING]")
print("Emergency-stop recovery can cause physical arm motion.")
print("Support the arm and clear the surrounding workspace.")
print("No JointCtrl commands will be sent.")

print("\n[RECOVERY] Starting recovery without text confirmation")

# Already in CAN control: do not reset the controller.
status = p.GetArmStatus()
if status.arm_status.ctrl_mode == 1 and status.arm_status.arm_status == 0:
    print("\n[SKIP] Already CAN_CTRL + NORMAL.")
    print("No reset commands sent.")
    print("Motors:", p.GetArmEnableStatus())
    raise SystemExit(0)

print("\n[1] Emergency Stop Recovery")
p.MotionCtrl_1(0x02, 0x00, 0x00)

time.sleep(1)

status, after_reset = show("AFTER RESET")

drift = max(
    abs(a - b)
    for a, b in zip(initial, after_reset)
)

print(f"Maximum joint movement: {drift:.3f} degrees")

if drift > 0.5:
    raise RuntimeError(
        "Unexpected movement after reset. "
        "CAN mode request aborted."
    )

if status.arm_status.arm_status != 0:
    raise RuntimeError(
        "Arm is not NORMAL after reset."
    )

print("\n[2] Request CAN + MOVE_J")
p.MotionCtrl_2(0x01, 0x01, 10, 0x00)

time.sleep(1)

status, final = show("AFTER CAN MODE REQUEST")

if status.arm_status.ctrl_mode != 1:
    raise RuntimeError(
        "CAN mode transition failed. "
        "Do not execute motion."
    )

if max(abs(a - b) for a, b in zip(initial, final)) > 0.5:
    raise RuntimeError(
        "Unexpected joint movement after mode transition."
    )

print("\n[OK] CAN control mode confirmed")
print("No joint motion commands were sent.")
print("Motor enable status:", p.GetArmEnableStatus())
