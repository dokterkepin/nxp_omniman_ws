"""The tool orientation the place policy was trained with for a target (no ROS needed)."""

from __future__ import annotations

import math


def tool_quaternion(x: float, y: float) -> tuple[float, float, float, float]:
    """Goal orientation (x, y, z, w) of ee_link for a target at (x, y) in the base frame.

    The place task trains with the tool flat (axis horizontal, pitch 0) and turned towards the
    target: yaw = atan2(y, x). Same as tool_orientation() in omniman_rl/mdp/commands.py.
    """
    yaw = math.atan2(y, x)
    s = math.sqrt(0.5)  # the reference: tool axis along +x, a quarter turn about y
    sz, cz = math.sin(yaw / 2.0), math.cos(yaw / 2.0)
    return (-sz * s, cz * s, sz * s, cz * s)
