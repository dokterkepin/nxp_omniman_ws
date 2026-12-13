"""Gripper waypoints around a cube for the approach policy (numpy, no ROS).

The same geometry as omniman_rl/mdp/commands.py, which the policy was trained with:

    pregrasp  behind the cube along the tool axis (the gripper points at it, a bit higher)
    grasp     the finger pads around the cube
    lift      straight up from the grasp
    place     a spot on the table, the same gripper pitch family

A waypoint is the pose of ee_link in base_link: position and quaternion (x, y, z, w).
The tool axis (ee_link z) points from the arm towards the cube, pitched down by `pitch`.
"""

from __future__ import annotations

import math

import numpy as np
import yaml

GRASP_OFFSET = 0.02  # m, the finger pads are centred this far along the tool axis from ee_link

# pitch (degrees) the arm can reach at a grasp point distance x, at the height of the cube
_PITCH_X = (0.0, 0.27, 0.33, 0.36, 0.39, 0.42, 0.45, 0.60)
_PITCH_MIN = (36.0, 36.0, 22.0, 20.0, 20.0, 20.0, 20.0, 20.0)
_PITCH_MAX = (60.0, 60.0, 60.0, 60.0, 52.0, 44.0, 34.0, 34.0)


def load_settings(path: str) -> dict:
    """Read approach_settings.yaml: set the pitch table, return the waypoint and home numbers."""
    global _PITCH_X, _PITCH_MIN, _PITCH_MAX
    with open(path) as f:
        data = yaml.safe_load(f)
    w = data["waypoints"]
    _PITCH_X, _PITCH_MIN, _PITCH_MAX = (tuple(w[k]) for k in ("pitch_x", "pitch_min", "pitch_max"))
    return {**w, "home_ee_pose": data["robot"]["home_ee_pose"]}


def pitch_for(x: float, fraction: float = 0.5) -> float:
    """Gripper pitch in radians for a grasp point at distance x: inside what the arm reaches."""
    low = np.interp(x, _PITCH_X, _PITCH_MIN)
    high = np.interp(x, _PITCH_X, _PITCH_MAX)
    return math.radians(low + (high - low) * fraction)


def _quat_mul(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return np.array(
        [
            aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw,
            aw * bw - ax * bx - ay * by - az * bz,
        ]
    )


def tool_orientation(pitch: float, yaw: float) -> np.ndarray:
    """ee_link quaternion (x, y, z, w) for a tool axis pitched down by pitch and turned by yaw."""
    # reference: tool axis along +x, finger direction along +y (ee_link x axis points down)
    s = math.sqrt(0.5)
    q_ref = np.array([0.0, s, 0.0, s])  # rotation of 90 degrees about y
    q_pitch = np.array([0.0, math.sin(pitch / 2), 0.0, math.cos(pitch / 2)])
    q_yaw = np.array([0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2)])
    return _quat_mul(q_yaw, _quat_mul(q_pitch, q_ref))


def tool_axis(pitch: float, yaw: float) -> np.ndarray:
    return np.array(
        [math.cos(pitch) * math.cos(yaw), math.cos(pitch) * math.sin(yaw), -math.sin(pitch)]
    )


def pregrasp_scale(x: float) -> float:
    """Near the base the arm has no room to stand back: the pregrasp distance shrinks to half."""
    return float(np.clip((x - 0.17) / 0.09, 0.5, 1.0))


def wrap_cube_yaw(yaw: float) -> float:
    """A cube looks the same every 90 degrees: the gripper turns by the smallest angle."""
    return (yaw + math.pi / 4) % (math.pi / 2) - math.pi / 4


def waypoint(grasp_point, pitch: float, yaw: float, back: float = 0.0) -> tuple:
    """Pose of ee_link that puts the finger pads at grasp_point (back metres behind it)."""
    axis = tool_axis(pitch, yaw)
    position = np.asarray(grasp_point, dtype=float) - (back + GRASP_OFFSET) * axis
    return position, tool_orientation(pitch, yaw)


def angle_between(q1, q2) -> float:
    """Smallest rotation angle in radians between two quaternions."""
    dot = abs(float(np.dot(q1, q2)))
    return 2.0 * math.acos(min(1.0, dot))


def yaw_of_quat(q) -> float:
    x, y, z, w = q
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
