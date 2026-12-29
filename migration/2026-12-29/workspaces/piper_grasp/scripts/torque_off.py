import time
from piper_sdk import C_PiperInterface_V2

piper = C_PiperInterface_V2(
    can_name="piper_can",
    judge_flag=False
)

piper.ConnectPort()
time.sleep(1)

print("Before:", piper.GetArmEnableStatus())

confirm = 'OFF'

if confirm != "OFF":
    raise SystemExit("Cancelled")

# 기존 teleop.py에서 사용한 종료 방식
piper.MotionCtrl_2(0x00, 0x01, 50, 0x00)
time.sleep(0.5)

piper.DisableArm(7)
time.sleep(1)

print("After:", piper.GetArmEnableStatus())
