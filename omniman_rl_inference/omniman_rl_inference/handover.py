"""The two decisions of the pick-and-place workflow, without ROS (tested in test/).

    pick finished  = the gripper is closed on the cube and the arm has stood still for a while
    place finished = the gripper has opened (the cube is let go)

and the tool orientation the place policy was trained with for a target.
"""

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


class PickFinished:
    """True once the gripper has been closed on the cube and the arm still for `still_time` s.

    update() takes the gripper joint position, the arm joint positions and the time (s).
    """

    def __init__(self, held_max: float, still_tolerance: float, still_time: float):
        self.held_max = held_max
        self.tolerance = still_tolerance
        self.still_time = still_time
        self.reset()

    def reset(self) -> None:
        self.ref: list[float] | None = None
        self.still_since: float | None = None

    def still_for(self, now: float) -> float:
        return 0.0 if self.still_since is None else now - self.still_since

    def update(self, gripper: float, arm: list[float], now: float) -> bool:
        if self.ref is None or max(abs(a - r) for a, r in zip(arm, self.ref)) > self.tolerance:
            self.ref = list(arm)  # moving: start counting again from here
            self.still_since = now
        if gripper > self.held_max:
            self.still_since = now  # not closed on the cube (open, or still closing)
            return False
        return now - self.still_since >= self.still_time


class PlaceFinished:
    """True once the gripper has been open for `delay` s: the policy let the cube go."""

    def __init__(self, open_min: float, delay: float):
        self.open_min = open_min
        self.delay = delay
        self.reset()

    def reset(self) -> None:
        self.open_since: float | None = None

    def update(self, gripper: float, now: float) -> bool:
        if gripper < self.open_min:
            self.open_since = None
            return False
        if self.open_since is None:
            self.open_since = now
        return now - self.open_since >= self.delay
