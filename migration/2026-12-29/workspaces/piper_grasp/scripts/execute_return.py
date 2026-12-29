#!/usr/bin/env python3
import argparse
import json
import math
import time
from bisect import bisect_right
from pathlib import Path

import piper_pose_keyboard as ctrl

ROOT = Path.home() / "piper_grasp/captures/latest"
JOINTS = [f"piper_joint{i}" for i in range(1, 7)]

HZ = 100
DT = 1.0 / HZ

MAX_SPEED_DEG_S = 18.0
MAX_ACCEL_DEG_S2 = 30.0


def build_cubic_trajectory(traj):
    names = traj["joints"]
    points = traj["trajectory"]

    if set(names) != set(JOINTS) or len(points) < 2:
        raise RuntimeError("Invalid return trajectory")

    indices = [names.index(n) for n in JOINTS]

    times = [float(p["time_s"]) for p in points]
    positions = [
        [math.degrees(p["positions_rad"][i]) for i in indices]
        for p in points
    ]

    if abs(times[0]) > 1e-5:
        raise RuntimeError("Trajectory must start at t=0")

    if any(
        b <= a for a, b in zip(times[:-1], times[1:])
    ):
        raise RuntimeError("Invalid trajectory timestamps")

    if not all(
        math.isfinite(v)
        for row in positions
        for v in row
    ):
        raise RuntimeError("Non-finite joint positions")

    n = len(times)

    # Monotone cubic Hermite tangents (PCHIP-style).
    # Avoids position overshoot on monotonic segments.
    velocities = [[0.0] * 6 for _ in range(n)]

    for j in range(6):
        slopes = [
            (positions[i+1][j] - positions[i][j])
            / (times[i+1] - times[i])
            for i in range(n-1)
        ]

        for i in range(1, n-1):
            d0 = slopes[i-1]
            d1 = slopes[i]

            if d0 * d1 <= 0:
                velocities[i][j] = 0.0
                continue

            h0 = times[i] - times[i-1]
            h1 = times[i+1] - times[i]

            w1 = 2*h1 + h0
            w2 = h1 + 2*h0

            velocities[i][j] = (
                (w1 + w2)
                / (w1/d0 + w2/d1)
            )

    # Zero endpoint velocities.
    velocities[0] = [0.0] * 6
    velocities[-1] = [0.0] * 6

    def sample(t):
        if t <= times[0]:
            return positions[0][:], [0.0]*6, [0.0]*6

        if t >= times[-1]:
            return positions[-1][:], [0.0]*6, [0.0]*6

        i = bisect_right(times, t) - 1
        i = min(i, n-2)

        h = times[i+1] - times[i]
        u = (t-times[i])/h

        u2 = u*u
        u3 = u2*u

        h00 = 2*u3 - 3*u2 + 1
        h10 = u3 - 2*u2 + u
        h01 = -2*u3 + 3*u2
        h11 = u3 - u2

        dh00 = 6*u2 - 6*u
        dh10 = 3*u2 - 4*u + 1
        dh01 = -6*u2 + 6*u
        dh11 = 3*u2 - 2*u

        ddh00 = 12*u - 6
        ddh10 = 6*u - 4
        ddh01 = -12*u + 6
        ddh11 = 6*u - 2

        q = []
        dq = []
        ddq = []

        for j in range(6):
            a = positions[i][j]
            b = positions[i+1][j]
            va = velocities[i][j]
            vb = velocities[i+1][j]

            q.append(
                h00*a + h10*h*va
                + h01*b + h11*h*vb
            )

            dq.append(
                (dh00*a + dh10*h*va
                 + dh01*b + dh11*h*vb) / h
            )

            ddq.append(
                (ddh00*a + ddh10*h*va
                 + ddh01*b + ddh11*h*vb) / (h*h)
            )

        return q, dq, ddq

    # Check sampled speed/acceleration, including segment boundaries.
    max_speed = 0.0
    max_accel = 0.0

    for i in range(n-1):
        h = times[i+1] - times[i]

        for k in range(11):
            t = times[i] + h*k/10
            _, dq, ddq = sample(
                min(t, times[-1] - 1e-10)
            )

            max_speed = max(
                max_speed, max(abs(x) for x in dq)
            )

            max_accel = max(
                max_accel, max(abs(x) for x in ddq)
            )

    # Time scaling preserves the geometric path.
    time_scale = max(
        1.0,
        max_speed/MAX_SPEED_DEG_S,
        math.sqrt(max_accel/MAX_ACCEL_DEG_S2),
    )

    # Small margin against numerical rounding.
    time_scale *= 1.02

    duration = times[-1] * time_scale
    steps = math.ceil(duration / DT)

    dense = []

    for k in range(steps+1):
        t_new = min(k*DT, duration)
        t_original = t_new/time_scale

        q, _, _ = sample(t_original)

        dense.append({
            "time_s": t_new,
            "positions_rad": [
                math.radians(x) for x in q
            ],
        })

    dense[-1]["time_s"] = duration
    dense[-1]["positions_rad"] = [
        math.radians(x) for x in positions[-1]
    ]

    # Ensure sampled commands satisfy the same speed check.
    sampled_max_speed = 0.0

    for a, b in zip(dense[:-1], dense[1:]):
        h = b["time_s"] - a["time_s"]

        if h <= 0:
            raise RuntimeError("Invalid dense timestamps")

        speed = max(
            abs(math.degrees(y-x))/h
            for x, y in zip(
                a["positions_rad"],
                b["positions_rad"],
            )
        )

        sampled_max_speed = max(
            sampled_max_speed, speed
        )

    if sampled_max_speed > MAX_SPEED_DEG_S + 0.01:
        raise RuntimeError(
            "Cubic speed limit exceeded"
        )

    result = dict(traj)
    result["trajectory"] = dense
    result["duration_s"] = duration
    result["trajectory_points"] = len(dense)
    result["interpolation"] = "cubic_hermite"
    result["control_hz"] = HZ

    print("\n=== CUBIC PREFLIGHT ===")
    print(f"Original duration: {times[-1]:.2f}s")
    print(f"New duration:      {duration:.2f}s")
    print(f"Time scaling:      {time_scale:.3f}")
    print(f"Original max speed: {max_speed:.3f} deg/s")
    print(f"Original max accel: {max_accel:.3f} deg/s²")
    print(f"New sampled max speed: {sampled_max_speed:.3f} deg/s")
    print(f"Output points: {len(dense)}")
    print("Control frequency: 100Hz")
    print("Interpolation: Cubic Hermite")

    return result


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--dry-run", action="store_true")
    args = parser.parse_args()

    source = ROOT / "return_planned_trajectory.json"

    traj = json.loads(source.read_text())
    cubic = build_cubic_trajectory(traj)

    output = ROOT / "return_cubic_trajectory.json"
    output.write_text(json.dumps(cubic))

    if args.dry_run:
        print("\n[DRY RUN OK] No robot motion")
        return

    # Existing real PiPER CAN executor.
    ctrl.DT = DT

    ctrl.piper.ConnectPort()
    time.sleep(1)

    ctrl.ensure_can_mode()

    print("\n[REAL PIPER RETURN]")
    print("S = STOP")
    print("T = STOP + TORQUE OFF")
    print("Interpolation: 100Hz Cubic")

    result = ctrl.execute(cubic)

    if result != "complete":
        raise RuntimeError(
            f"Return interrupted: {result}"
        )

    print("\n[RETURN COMPLETE]")
    print("Motors remain enabled.")


if __name__ == "__main__":
    main()
