"""Alternating-tripod foot placement and analytic IK for the PhantomX leg geometry."""

from math import acos, atan2, cos, hypot, pi, sin

import numpy as np

# Hip mounts and headings in the base frame, x forward, y left, z up, metres.
LEGS = (
    ("rf", 0.1248, -0.06164, -45, 0),
    ("rm", 0, -0.1034, -90, 0.5),
    ("rr", -0.1248, -0.06164, -135, 0),
    ("lf", 0.1248, 0.06164, 45, 0.5),
    ("lm", 0, 0.1034, 90, 0),
    ("lr", -0.1248, 0.06164, 135, 0.5),
)
DOFS = tuple(f"j_{joint}_{leg}" for leg, *_ in LEGS for joint in ("c1", "thigh", "tibia"))
TASKS = ("stand", "forward", "reverse", "turn_left")
FOOT_RADIUS = 0.1473
FOOT_DEPTH = 0.17505
FEMUR = hypot(0.0645, 0.0145)
TIBIA = hypot(0.0288, 0.16055)
FEMUR_OFFSET = atan2(0.0145, 0.0645)
TIBIA_OFFSET = atan2(0.16055, 0.0288)
DUTY = 0.62
STRIDE = 0.064
CLEARANCE = 0.035


def leg_ik(x, y, depth, heading):
    """Solve for the positive-elbow branch; return joints in native URDF conventions."""
    reach = hypot(x, y) - 0.054
    cosine = (reach * reach + depth * depth - FEMUR**2 - TIBIA**2) / (2 * FEMUR * TIBIA)
    if not -1.000001 <= cosine <= 1.000001:
        raise ValueError(f"unreachable foot target: x={x}, y={y}, depth={depth}")
    elbow = acos(max(-1.0, min(1.0, cosine)))
    thigh = atan2(depth, reach) - atan2(TIBIA * sin(elbow), FEMUR + TIBIA * cos(elbow)) - FEMUR_OFFSET
    yaw = (atan2(y, x) - heading + pi) % (2 * pi) - pi
    return yaw, thigh, TIBIA_OFFSET - FEMUR_OFFSET - elbow


def targets(task, t, period, swing_clearance_m=CLEARANCE):
    """Body-relative foot motion. The body is moved only by the ground reactions."""
    if task not in TASKS:
        raise ValueError(f"unknown task {task!r}")
    angles = []
    # Fade in from the relaxed stance during the first half cycle.
    ramp = min(1.0, 2 * t / period) if task != "stand" else 0.0
    for _, hip_x, hip_y, degrees, offset in LEGS:
        heading = degrees * pi / 180
        x, y = FOOT_RADIUS * cos(heading), FOOT_RADIUS * sin(heading)
        phase = (t / period + offset) % 1
        if phase < DUTY:
            sweep, lift = 0.5 - phase / DUTY, 0.0
        else:
            u = (phase - DUTY) / (1 - DUTY)
            sweep = u * u * (3 - 2 * u) - 0.5
            lift = sin(pi * u) ** 2
        distance = STRIDE * ramp * sweep
        if task == "turn_left":
            # Opposite body yaw during stance, about the body's center.
            theta = distance / 0.25
            bx, by = hip_x + x, hip_y + y
            x, y = cos(theta) * bx - sin(theta) * by - hip_x, sin(theta) * bx + cos(theta) * by - hip_y
        else:
            x += distance * (-1 if task == "reverse" else 1)
        angles.extend(leg_ik(x, y, FOOT_DEPTH - swing_clearance_m * ramp * lift, heading))
    return np.asarray(angles, dtype=np.float32)
