"""Dobot Magician joint limits and the JESTER operating envelope."""

from math import isfinite

# Dobot Magician User Guide V2.3.1, §2.4.1. Units are degrees.
HARD_LIMITS = ((-90.0, 90.0), (0.0, 85.0), (-10.0, 90.0), (-90.0, 90.0))

# Keep both links in the central part of their travel, including when either
# link reaches its endpoint first. Reserve a further two degrees for tracking.
OPERATING_LIMITS = ((-75.0, 75.0), (30.0, 60.0), (30.0, 60.0), (-75.0, 75.0))
COMMAND_LIMITS = tuple((low + 2.0, high - 2.0) for low, high in OPERATING_LIMITS)

# Dobot Magician Communication Protocol V1.1.5, §1.6.
HOME_JOINTS = (0.0, 45.0, 45.0, 0.0)
FOLLOW_STEP_DEG = 4.0
ARRIVAL_TOLERANCE_DEG = 0.5


class MotionError(RuntimeError):
    """Motion was refused or its safe completion could not be verified."""


def validate_joints(joints, limits, label):
    if len(joints) != 4:
        raise MotionError(f"{label} must contain four joint angles")
    for axis, (angle, (low, high)) in enumerate(zip(joints, limits), 1):
        if not isfinite(angle) or not low <= angle <= high:
            raise MotionError(f"{label} J{axis}={angle:.2f}° outside {low:g}° to {high:g}°")


def clamp_leader(joints):
    validate_joints(joints, HARD_LIMITS, "Leader")
    return tuple(max(low, min(angle, high)) for angle, (low, high) in zip(joints, COMMAND_LIMITS))


def joint_error(first, second):
    return max(abs(a - b) for a, b in zip(first, second))
