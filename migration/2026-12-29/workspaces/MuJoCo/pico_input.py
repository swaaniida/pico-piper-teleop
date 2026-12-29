"""PICO input adapters for MuJoCo; no robot/CAN/ROS dependencies."""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
import sys
import time

import numpy as np


PIPER_TRACER_ROOT = Path(__file__).resolve().parent.parent / "piper_tracer"
XRT_BINDING_DIR = PIPER_TRACER_ROOT / "src/XRoboToolkit-PC-Service-Pybind"
STALE_TIMEOUT_S = 0.2


@dataclass(frozen=True)
class PicoSample:
    timestamp_ns: int
    received_monotonic: float
    right_pose: np.ndarray
    right_grip: float
    right_trigger: float
    right_axis: np.ndarray
    left_axis: np.ndarray
    left_grip: float
    a_button: bool
    b_button: bool
    stale: bool = False


class PicoInput:
    """Read XRoboToolkit state and detect a non-advancing service timestamp."""

    def __init__(self, stale_timeout_s: float = STALE_TIMEOUT_S,
                 connect_timeout_s: float = 3.0) -> None:
        if str(XRT_BINDING_DIR) not in sys.path:
            sys.path.insert(0, str(XRT_BINDING_DIR))
        try:
            import xrobotoolkit_sdk as xrt
        except Exception as exc:
            raise RuntimeError(
                f"cannot import xrobotoolkit_sdk from {XRT_BINDING_DIR}; "
                "use --no-pico for the scripted simulator input"
            ) from exc
        self._xrt = xrt
        self._stale_timeout_s = stale_timeout_s
        self._last_timestamp_ns: int | None = None
        self._last_change = time.monotonic()
        self._closed = False
        self._xrt.init()
        deadline = time.monotonic() + connect_timeout_s
        while time.monotonic() < deadline:
            timestamp_ns = int(self._xrt.get_time_stamp_ns())
            pose = np.asarray(self._xrt.get_right_controller_pose(), dtype=float)
            if (
                timestamp_ns > 0
                and pose.shape == (7,)
                and np.all(np.isfinite(pose))
                and np.linalg.norm(pose[3:7]) > 1e-8
            ):
                self._last_timestamp_ns = timestamp_ns
                self._last_change = time.monotonic()
                return
            time.sleep(0.05)
        # Do not close or raise while the vendor SDK's discovery callback may
        # still be running: that SDK can abort on a startup-time teardown race.
        # Returning is safe because read() marks the all-zero stream stale.
        print(
            "WARNING: XR service is reachable but no PICO tracking frames arrived. "
            "Set the PICO Send target to this PC, enable Controller Tracking and "
            "Data & Control > Send, and keep the XR app active.",
            flush=True,
        )

    def read(self) -> PicoSample:
        now = time.monotonic()
        timestamp_ns = int(self._xrt.get_time_stamp_ns())
        if self._last_timestamp_ns is None or timestamp_ns != self._last_timestamp_ns:
            self._last_timestamp_ns = timestamp_ns
            self._last_change = now
        pose = np.asarray(self._xrt.get_right_controller_pose(), dtype=float)
        valid_pose = (
            pose.shape == (7,)
            and np.all(np.isfinite(pose))
            and np.linalg.norm(pose[3:7]) > 1e-8
        )
        stale = now - self._last_change > self._stale_timeout_s or not valid_pose
        if not valid_pose:
            pose = np.full(7, np.nan)
        return PicoSample(
            timestamp_ns=timestamp_ns,
            received_monotonic=now,
            right_pose=pose,
            right_grip=float(self._xrt.get_right_grip()),
            right_trigger=float(self._xrt.get_right_trigger()),
            right_axis=np.asarray(self._xrt.get_right_axis(), dtype=float),
            left_axis=np.asarray(self._xrt.get_left_axis(), dtype=float),
            left_grip=float(self._xrt.get_left_grip()),
            a_button=bool(self._xrt.get_A_button()),
            b_button=bool(self._xrt.get_B_button()),
            stale=stale,
        )

    def close(self) -> None:
        if not self._closed:
            self._xrt.close()
            self._closed = True


class MockPicoInput:
    """Deterministic test input that only drives MuJoCo, never real hardware."""

    def __init__(self) -> None:
        self._start = time.monotonic()
        self._sequence = 0

    def read(self) -> PicoSample:
        now = time.monotonic()
        elapsed = now - self._start
        self._sequence += 1
        # Establish clutch, translate in headset X/Z, rotate the wrist, exercise
        # gripper, then briefly drive the simulated base forward and yaw.
        pose = np.array([0.25, 1.10, -0.35, 0.0, 0.0, 0.0, 1.0])
        if 1.0 <= elapsed < 4.0:
            phase = elapsed - 1.0
            pose[0] += 0.035 * np.sin(phase * 1.2)
            pose[2] += 0.045 * np.sin(phase * 0.8)
            angle = 0.20 * np.sin(phase)
            pose[5:7] = [np.sin(angle / 2.0), np.cos(angle / 2.0)]
        right_grip = 1.0 if 0.8 <= elapsed < 4.2 else 0.0
        trigger = np.clip((elapsed - 2.0) / 1.0, 0.0, 1.0) if elapsed < 3.5 else 0.0
        left_grip = 1.0 if 4.5 <= elapsed < 6.5 else 0.0
        left_axis = np.array([0.0, 0.65 if left_grip else 0.0])
        right_axis = np.array([0.35 if 5.5 <= elapsed < 6.5 else 0.0, 0.0])
        a_button = 7.0 <= elapsed < 7.25
        return PicoSample(
            timestamp_ns=self._sequence * 20_000_000,
            received_monotonic=now,
            right_pose=pose,
            right_grip=right_grip,
            right_trigger=float(trigger),
            right_axis=right_axis,
            left_axis=left_axis,
            left_grip=left_grip,
            a_button=a_button,
            b_button=False,
            stale=False,
        )

    def close(self) -> None:
        pass
