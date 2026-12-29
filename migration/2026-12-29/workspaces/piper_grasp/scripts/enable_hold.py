import time
from piper_sdk import C_PiperInterface_V2

CAN_NAME = "piper_can"
SPEED_PERCENT = 10

piper = C_PiperInterface_V2(
    can_name=CAN_NAME,
    judge_flag=False
)

piper.ConnectPort()
time.sleep(1.0)


def read_joints():
    feedback = piper.GetArmJointMsgs()

    if feedback.Hz <= 0:
        raise RuntimeError("No joint feedback")

    if time.time() - feedback.time_stamp > 0.5:
        raise RuntimeError("Stale joint feedback")

    state = feedback.joint_state

    return [
        state.joint_1,
        state.joint_2,
        state.joint_3,
        state.joint_4,
        state.joint_5,
        state.joint_6,
    ]


def send_hold(target):
    piper.MotionCtrl_2(
        0x01, 0x01, SPEED_PERCENT, 0x00
    )
    piper.JointCtrl(*target)


# 1. 현재 관절 상태 확인
joints = read_joints()

print("Current joints (deg):")
print([round(q / 1000, 3) for q in joints])

print("Motor enabled:")
print(piper.GetArmEnableStatus())

# 2. 명시적인 사용자 확인
print("\nWARNING: Enabling motors may cause movement.")
print("Support the arm and check the emergency stop.")

confirm = 'ENABLE'

if confirm != "ENABLE":
    print("Cancelled. No motor enable command sent.")
    raise SystemExit(0)

# 3. 현재 관절 자세 유지 + 모터 활성화
deadline = time.monotonic() + 3.0

while time.monotonic() < deadline:
    send_hold(joints)

    if all(piper.GetArmEnableStatus()):
        break

    piper.EnableArm(7)
    time.sleep(0.02)

if not all(piper.GetArmEnableStatus()):
    raise RuntimeError("Motor enable failed")

print("All motors enabled.")

# 4. 현재 자세 유지
start = time.monotonic()

while time.monotonic() - start < 3.0:
    send_hold(joints)
    time.sleep(0.02)

print("Final joints:")
print([round(q / 1000, 3) for q in read_joints()])

print("Hold test finished.")
print("WARNING: Motors may remain enabled.")