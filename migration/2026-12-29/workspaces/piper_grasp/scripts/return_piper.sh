#!/usr/bin/env bash
set -euo pipefail

ROOT="$HOME/piper_grasp"
PY="$ROOT/.venv/bin/python"
LATEST="$ROOT/captures/latest"

echo "===================================="
echo " PiPER RETURN + TORQUE OFF"
echo "===================================="

# 1. Capture current joints and plan return to Park.
"$ROOT/scripts/prepare_return_to_start.sh"

# 2. Skip movement if already at Park.
ALREADY=$("$PY" - <<'PYCHECK'
import json
from pathlib import Path

p = Path.home() / "piper_grasp/captures/latest/return_start_deg.json"
data = json.loads(p.read_text())
print("1" if data["already"] else "0")
PYCHECK
)

if [ "$ALREADY" = "1" ]; then
    echo "[PARK] Already at target."
else
    echo "[RETURN] Executing 100Hz Cubic trajectory"

    "$PY" -u "$ROOT/scripts/execute_return.py"

    echo "[RETURN COMPLETE]"
fi

# 3. Verify real robot pose and stationary state.
echo "[VERIFY] Capturing actual joint state"

"$PY" -u "$ROOT/scripts/capture_live_piper_state.py"

"$PY" - <<'PYCHECK'
import json
import math
from pathlib import Path

root = Path.home() / "piper_grasp"

config = json.loads(
    (root / "config/robot_poses.json").read_text()
)
park = config["park"]

if not park.get("verified_on_real_robot", False):
    raise RuntimeError("Park pose not verified")

state = json.loads(
    (root / "captures/latest/robot_state_live.json").read_text()
)

actual = [
    math.degrees(v)
    for v in state["q_capture_estimated_rad"]
]
goal = park["joints_deg"]

error = max(abs(a - b) for a, b in zip(actual, goal))

print("Actual joints:", [round(x, 3) for x in actual])
print("Park goal:", goal)
print(f"Maximum position error: {error:.3f} deg")

if error > 1.0:
    raise RuntimeError(
        "Park position not reached. Torque off cancelled."
    )

print("[VERIFIED] Robot at Park position")
PYCHECK

# 4. Check motor status and disable torque if needed.
echo "[TORQUE] Checking motor state"

"$PY" -u - <<'PYCHECK'
import time
from piper_sdk import C_PiperInterface_V2

p = C_PiperInterface_V2(
    can_name="piper_can",
    judge_flag=False,
)
p.ConnectPort()
time.sleep(1.0)

status = p.GetArmEnableStatus()
print("Motor enabled:", status)

if not any(status):
    print("[TORQUE OFF] Already disabled")
    raise SystemExit(0)

# Park has been reached; disable arm motors.
p.MotionCtrl_1(0x01, 0, 0)
p.DisableArm(7)

time.sleep(0.5)
status = p.GetArmEnableStatus()

print("Final motor enabled:", status)

if any(status):
    raise RuntimeError("Torque OFF not confirmed")

print("[TORQUE OFF COMPLETE]")
PYCHECK

echo
echo "===================================="
echo " RETURN + TORQUE OFF COMPLETE"
echo "===================================="
