"""Tracer-like PICO commands visualized through the As2 free base."""

from __future__ import annotations

import math

import mujoco
import numpy as np


DEADZONE = 0.15
GRIP_THRESHOLD = 0.9
# The physical Tracer path uses 0.15 m/s and 0.40 rad/s. That speed looks
# unnaturally slow on the shorter-legged As2, so this simulation adaptation
# uses a quicker trot envelope while preserving the same stick shaping.
LINEAR_LIMIT_MPS = 0.35
ANGULAR_LIMIT_RAD_S = 0.70
AS2_HALF_TRACK_M = 0.165
YAW_GAIT_GAIN = 1.00
FORWARD_GAIT_GAIN = 1.12
REVERSE_GAIT_GAIN = 0.82
CARDINAL_WARP_EXPONENT = math.log(2.0 / 3.0) / math.log(0.5)

# Explicit calibration switches: do not hide a frame mismatch in joystick math.
BASE_FORWARD_SIGN = 1.0
BASE_YAW_SIGN = 1.0
BASE_PITCH_SIGN = 1.0
BASE_ROLL_SIGN = 1.0
MAX_PITCH_RAD = math.radians(11.0)
MAX_ROLL_RAD = math.radians(11.0)
# Slower leg-mediated pitch/roll response for extra tip-over margin. This
# reduces the initial slew rate by 25% without changing the commanded range.
ATTITUDE_SMOOTHING_S = 0.16
TWIST_SMOOTHING_S = 0.10


def axis(value: float) -> float:
    """Exact shaping used by piper_tracer/tracer_mini/control.py."""
    value = max(-1.0, min(1.0, float(value)))
    if abs(value) <= DEADZONE:
        return 0.0
    return (abs(value) - DEADZONE) / (1.0 - DEADZONE) * (1.0 if value > 0 else -1.0)


def radial_axis(values: np.ndarray) -> np.ndarray:
    """Circular deadzone/remap preserving all 360-degree stick directions."""
    vector = np.asarray(values, dtype=float)[:2]
    if vector.shape != (2,) or not np.all(np.isfinite(vector)):
        return np.zeros(2)
    magnitude = float(np.linalg.norm(vector))
    if magnitude <= DEADZONE:
        return np.zeros(2)
    direction = vector / magnitude
    remapped = min((magnitude - DEADZONE) / (1.0 - DEADZONE), 1.0)
    return direction * remapped


def warp_cardinal_angle(vector: np.ndarray) -> np.ndarray:
    """Map 45 degrees to 60 degrees with four-quadrant rotational symmetry."""
    vector = np.asarray(vector, dtype=float)
    magnitude = float(np.linalg.norm(vector))
    if magnitude < 1e-12:
        return np.zeros(2)
    angle = math.atan2(vector[1], vector[0]) % (2.0 * math.pi)
    quadrant_width = math.pi / 2.0
    quadrant = int(angle // quadrant_width)
    local = (angle - quadrant * quadrant_width) / quadrant_width
    warped_local = local ** CARDINAL_WARP_EXPONENT
    warped_angle = (quadrant + warped_local) * quadrant_width
    return magnitude * np.array([math.cos(warped_angle), math.sin(warped_angle)])


def _yaw_quaternion(delta_yaw: float) -> np.ndarray:
    return np.array([math.cos(delta_yaw / 2.0), 0.0, 0.0, math.sin(delta_yaw / 2.0)])


class KinematicBaseBridge:
    def __init__(self, model: mujoco.MjModel) -> None:
        joint_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "floating_base_joint")
        if joint_id < 0 or model.jnt_type[joint_id] != mujoco.mjtJoint.mjJNT_FREE:
            raise RuntimeError("floating_base_joint free joint is required")
        self.qpos_adr = int(model.jnt_qposadr[joint_id])
        self.dof_adr = int(model.jnt_dofadr[joint_id])
        self.linear = 0.0
        self.angular = 0.0
        self.linear_target = 0.0
        self.angular_target = 0.0
        self.pitch_target = 0.0
        self.roll_target = 0.0

    def command(self, left_axis: np.ndarray, right_axis: np.ndarray,
                left_grip: float, guarded: bool) -> tuple[float, float]:
        if guarded or left_grip <= GRIP_THRESHOLD:
            self.stop()
            return self.linear, self.angular
        if left_axis.shape[0] < 2 or right_axis.shape[0] < 1:
            self.stop()
            return self.linear, self.angular
        self.linear = BASE_FORWARD_SIGN * axis(left_axis[1]) * LINEAR_LIMIT_MPS
        self.angular = BASE_YAW_SIGN * -axis(right_axis[0]) * ANGULAR_LIMIT_RAD_S
        return self.linear, self.angular

    def stop(self) -> None:
        self.linear = 0.0
        self.angular = 0.0
        self.linear_target = 0.0
        self.angular_target = 0.0
        self.pitch_target = 0.0
        self.roll_target = 0.0

    def command_body_layout(self, right_axis: np.ndarray, left_axis: np.ndarray,
                            left_grip: float, guarded: bool) -> tuple[float, float, float, float]:
        """Right stick drives twist; left stick drives base pitch and roll."""
        if guarded or left_grip <= GRIP_THRESHOLD:
            self.linear_target = 0.0
            self.angular_target = 0.0
            self.pitch_target = 0.0
            self.roll_target = 0.0
            return self.linear, self.angular, self.pitch_target, self.roll_target
        if right_axis.shape[0] < 2 or left_axis.shape[0] < 2:
            self.stop()
            return self.linear, self.angular, self.pitch_target, self.roll_target
        right = radial_axis(right_axis)
        left = radial_axis(left_axis)
        self.linear_target = BASE_FORWARD_SIGN * right[1] * LINEAR_LIMIT_MPS
        self.angular_target = BASE_YAW_SIGN * -right[0] * ANGULAR_LIMIT_RAD_S
        # As2 +X is forward and +Y is left. Positive pitch lowers the nose;
        # positive roll lowers the right side, matching the requested sticks.
        self.pitch_target = BASE_PITCH_SIGN * left[1] * MAX_PITCH_RAD
        self.roll_target = BASE_ROLL_SIGN * left[0] * MAX_ROLL_RAD
        return self.linear, self.angular, self.pitch_target, self.roll_target

    def update_body_commands(self, dt: float) -> None:
        """Smooth desired twist at physics rate without changing its direction."""
        alpha = 1.0 - math.exp(-dt / TWIST_SMOOTHING_S)
        self.linear += alpha * (self.linear_target - self.linear)
        self.angular += alpha * (self.angular_target - self.angular)

    def integrate(self, data: mujoco.MjData, dt: float) -> None:
        if self.linear == 0.0 and self.angular == 0.0:
            return
        qadr, dadr = self.qpos_adr, self.dof_adr
        quat = data.qpos[qadr + 3:qadr + 7]
        rotation = np.empty(9)
        mujoco.mju_quat2Mat(rotation, quat)
        forward = rotation.reshape(3, 3)[:, 0]
        planar_norm = np.linalg.norm(forward[:2])
        if planar_norm > 1e-8:
            data.qpos[qadr:qadr + 2] += self.linear * dt * forward[:2] / planar_norm
        if self.angular:
            updated = np.empty(4)
            mujoco.mju_mulQuat(updated, _yaw_quaternion(self.angular * dt), quat.copy())
            data.qpos[qadr + 3:qadr + 7] = updated / np.linalg.norm(updated)
        # Kinematic x/y/yaw owns these channels; vertical/tilt dynamics remain.
        data.qvel[dadr:dadr + 2] = 0.0
        data.qvel[dadr + 5] = 0.0

class TrotGaitBridge:
    """Velocity-synchronized diagonal trot for the kinematic As2 base.

    The free base still follows the commanded planar twist, while this bridge
    generates physically plausible stance/swing leg targets so locomotion is
    visible instead of a rigid-body slide. FL+RR and FR+RL alternate.
    """

    # qpos ordering used by the main loop: FL, FR, RL, RR; hip/thigh/calf.
    SIDE_Y = np.array([1.0, -1.0, 1.0, -1.0])
    PHASE_OFFSET = np.array([0.0, 0.5, 0.5, 0.0])

    def __init__(self) -> None:
        self.phase = 0.0
        self.activity = 0.0

    def target(self, nominal: np.ndarray, linear: float, angular: float,
               dt: float) -> np.ndarray:
        target = np.asarray(nominal, dtype=float).reshape(4, 3).copy()
        # Normalize translation and yaw independently. Converting yaw through
        # track width and then dividing by the (larger) As2 linear limit made a
        # full in-place turn only 33% gait activity, leaving every foot planted.
        translation = linear / LINEAR_LIMIT_MPS
        translation *= FORWARD_GAIT_GAIN if translation >= 0.0 else REVERSE_GAIT_GAIN
        normalized = (
            translation
            - YAW_GAIT_GAIN * angular / ANGULAR_LIMIT_RAD_S * self.SIDE_Y
        )
        # Reverse arcs are mechanically more efficient on this leg geometry.
        # Attenuate only the coupled reverse+turn case; straight reverse and
        # pure in-place yaw keep their calibrated values.
        if linear < 0.0 and abs(angular) > 1e-6:
            turn_fraction = min(abs(angular) / ANGULAR_LIMIT_RAD_S, 1.0)
            normalized *= 1.0 - 0.25 * turn_fraction
        # Do not normalize the mixed pair back to one. At a 45-degree stick
        # angle the outer side needs sqrt(2) stride while the inner side stops;
        # scaling it to [1, 0] discarded too much forward motion.
        max_mixed_stride = 1.50
        normalized = np.clip(normalized, -max_mixed_stride, max_mixed_stride)
        requested_activity = min(
            math.hypot(
                linear / LINEAR_LIMIT_MPS,
                angular / ANGULAR_LIMIT_RAD_S,
            ),
            1.0,
        )
        # Quick engagement and a gentler return to the neutral stance.
        blend_tau = 0.10 if requested_activity > self.activity else 0.22
        blend = 1.0 - math.exp(-dt / blend_tau)
        self.activity += blend * (requested_activity - self.activity)
        if self.activity < 1e-3:
            self.activity = 0.0
            return target.reshape(-1)

        # Keep the gait slow enough for the torque-controlled legs to track.
        frequency_hz = 1.35 + 1.35 * self.activity
        self.phase = (self.phase + frequency_hz * dt) % 1.0
        for leg in range(4):
            phase = (self.phase + self.PHASE_OFFSET[leg]) % 1.0
            # Positive thigh angle moves the foot rearward on this As2 model.
            stride = 0.15 * normalized[leg] * self.activity
            if phase < 0.5:  # stance: front -> rear relative to the body
                longitudinal = -stride + 4.0 * stride * phase
                lift = 0.0
            else:  # swing: return rear -> front while flexing the knee
                swing = (phase - 0.5) * 2.0
                longitudinal = stride * (1.0 - 2.0 * swing)
                lift = math.sin(math.pi * swing)
            target[leg, 1] += longitudinal
            target[leg, 2] -= 0.30 * self.activity * lift
            # A small coupled thigh motion keeps the lifted foot compact.
            target[leg, 1] += 0.06 * self.activity * lift
        return target.reshape(-1)


class DynamicPostureBridge:
    """Create crouch/tilt through leg joints, never by writing base pose."""

    FRONT_SIGN = np.array([1.0, 1.0, -1.0, -1.0])
    SIDE_Y = np.array([1.0, -1.0, 1.0, -1.0])

    def __init__(self) -> None:
        self.pitch = 0.0
        self.roll = 0.0

    def target(self, nominal: np.ndarray, pitch_target: float,
               roll_target: float, dt: float) -> np.ndarray:
        alpha = 1.0 - math.exp(-dt / ATTITUDE_SMOOTHING_S)
        self.pitch += alpha * (pitch_target - self.pitch)
        self.roll += alpha * (roll_target - self.roll)
        pitch = self.pitch / MAX_PITCH_RAD
        roll = self.roll / MAX_ROLL_RAD
        differential = pitch * self.FRONT_SIGN - roll * self.SIDE_Y
        magnitude = min(max(abs(pitch), abs(roll)), 1.0)
        span = float(np.ptp(differential))
        if magnitude < 1e-4 or span < 1e-8:
            return np.asarray(nominal, dtype=float).copy()
        distribution = (differential - np.min(differential)) / span
        # All legs crouch slightly for load margin; the short side folds most.
        fold = magnitude * (0.15 + 0.85 * distribution)
        target = np.asarray(nominal, dtype=float).reshape(4, 3).copy()
        target[:, 1] += 0.24 * fold
        target[:, 2] -= 0.40 * fold
        return target.reshape(-1)
