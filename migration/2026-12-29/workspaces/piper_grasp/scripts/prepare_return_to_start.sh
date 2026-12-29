#!/usr/bin/env bash
set -eo pipefail

ROOT="$HOME/piper_grasp"
LATEST="$ROOT/captures/latest"
PY="$ROOT/.venv/bin/python"

source /opt/ros/humble/setup.bash
source "$HOME/piper_ros2_ws/install/setup.bash"

echo
echo "=== 1. CAPTURE CURRENT REAL JOINTS ==="

"$PY" -u "$ROOT/scripts/capture_live_piper_state.py"

echo
echo "=== 2. READ START AND GOAL ==="

"$PY" - <<'PY'
import json
import math
from pathlib import Path

root = Path.home() / "piper_grasp/captures/latest"

state = json.loads(
    (root / "robot_state_live.json").read_text()
)

config = json.loads(
    (Path.home() / "piper_grasp/config/robot_poses.json").read_text()
)

park = config.get("park")

if not park or not park.get("verified_on_real_robot", False):
    raise RuntimeError(
        "Park pose is not verified. "
        "Register a physically supported Park pose first."
    )

start = [
    math.degrees(x)
    for x in state["q_capture_estimated_rad"]
]

goal = [float(x) for x in park["joints_deg"]]

if len(start) != 6 or len(goal) != 6:
    raise RuntimeError("Expected six joint angles")

if not all(math.isfinite(x) for x in start + goal):
    raise RuntimeError("Non-finite joint angle")

print("Current:", [round(x, 3) for x in start])
print("Return goal:", [round(x, 3) for x in goal])

already = max(abs(a-b) for a,b in zip(start,goal)) < 0.2

(root / "return_start_deg.json").write_text(
    json.dumps({"start": start, "goal": goal, "already": already}, indent=2)
)

(root / "robot_state_return.json").write_text(
    json.dumps(state, indent=2)
)
PY

echo
# Skip planning when already at the verified Park target.
if "$PY" - <<'PYCHECK'
import json
from pathlib import Path

p = Path.home() / "piper_grasp/captures/latest/return_start_deg.json"
raise SystemExit(0 if json.loads(p.read_text())["already"] else 1)
PYCHECK
then
    echo "[PARK] Already at target; no movement required."
    exit 0
fi

echo "=== 3. MOVEIT PLAN ==="

readarray -t VALUES < <(
    "$PY" - <<'PY'
import json
from pathlib import Path

p = Path.home() / "piper_grasp/captures/latest/return_start_deg.json"
data = json.loads(p.read_text())

for x in data["start"] + data["goal"]:
    print(x)
PY
)

START=("${VALUES[@]:0:6}")
GOAL=("${VALUES[@]:6:6}")

/usr/bin/python3 -u "$ROOT/scripts/plan_to_pose.py" \
    --start-deg "${START[@]}" \
    --goal-deg "${GOAL[@]}" \
    --output "$LATEST/pose_return.json" \
    --velocity-scaling 0.9

echo
echo "=== 4. CONVERT AND VALIDATE TRAJECTORY ==="

"$PY" - <<'PY'
import json
import math
from pathlib import Path

root = Path.home() / "piper_grasp/captures/latest"

plan = json.loads(
    (root / "pose_return.json").read_text()
)

points = plan["trajectory"]
names = plan["joints"]

if len(points) < 2:
    raise RuntimeError("Invalid MoveIt trajectory")

if set(names) != {
    f"piper_joint{i}" for i in range(1,7)
}:
    raise RuntimeError("Unexpected joint names")

# Apply the configured 12 deg/s segment-speed limit.
max_speed = 0.0

for a,b in zip(points[:-1], points[1:]):
    dt = b["time_s"] - a["time_s"]

    if dt <= 0:
        raise RuntimeError("Non-increasing trajectory time")

    speed = max(
        abs(math.degrees(y-x)) / dt
        for x,y in zip(
            a["positions_rad"],
            b["positions_rad"]
        )
    )

    max_speed = max(max_speed, speed)

scale = max(1.0, max_speed / 18.0)

for point in points:
    point["time_s"] *= scale

    # Explicitly supply zeros; linear mode ignores these.
    point["velocities_rad_s"] = [0.0]*6
    point["accelerations_rad_s2"] = [0.0]*6

plan.update({
    "plan_only": True,
    "start_source": "captured_real_piper_joints",
    "goal_source": "verified_park_pose",
    "duration_s": points[-1]["time_s"],
    "trajectory_points": len(points),
})

out = root / "return_planned_trajectory.json"
out.write_text(json.dumps(plan, indent=2))

print("Output:", out)
print("Points:", len(points))
print("Duration:", round(points[-1]["time_s"], 2), "s")
print("Maximum segment speed:", round(max_speed/scale,3), "deg/s")
print("Interpolation: 100Hz CUBIC")
PY

echo
echo "=== 5. DRY RUN ==="

"$PY" -u "$ROOT/scripts/execute_return.py" --dry-run

echo
echo "[READY] Return trajectory prepared."
echo "No robot motion commanded."
