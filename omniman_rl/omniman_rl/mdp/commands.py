"""Waypoint command for the approach task: a gripper pose next to a cube on the table.

The robot side steps through four waypoints, the training does the same in this order:

    0 pregrasp  behind the cube along the tool axis, a bit higher (the gripper still points at it)
    1 grasp     the finger pads around the cube
    2 lift      straight up from the grasp
    3 place     a spot on the table ahead of the cube, or behind it when ahead is out of reach

The command is the pose of ee_link in the robot base frame: position (x, y, z) and the
orientation as a quaternion (x, y, z, w). The gripper pitch (how far the tool axis points down)
is chosen inside what the arm can reach at that distance, the yaw is 0 (the cube stands straight).

ee_link orientation used here (checked against the arm forward kinematics):
    z axis = tool axis, points away from the arm towards the cube:
             (cos p cos yaw, cos p sin yaw, -sin p)
    y axis = finger opening direction, horizontal
    The finger pads are centred GRASP_OFFSET metres along the z axis from ee_link.
"""

from __future__ import annotations

import math
from collections.abc import Sequence
from typing import TYPE_CHECKING

import torch

from isaaclab.envs.mdp import UniformPoseCommand, UniformPoseCommandCfg
from isaaclab.utils import configclass
from isaaclab.utils.math import (
    quat_apply,
    quat_from_euler_xyz,
    quat_from_matrix,
    quat_mul,
    subtract_frame_transforms,
)

from .observations import yaw_from_quat_xyzw
from .rewards import table_top_height

if TYPE_CHECKING:
    from isaaclab.envs import ManagerBasedRLEnv

PREGRASP, GRASP, LIFT, PLACE = 0, 1, 2, 3

# pitch (degrees, tool axis pointing down) the arm can reach at a grasp point distance x, at the
# height of the cube, for y up to +-0.08. Found by inverse kinematics within the joint limits, with
# about 5 degrees of margin: near the base only a steep gripper reaches the cube, further out a
# flatter one. Flatter than about 30 degrees needs a very different arm shape, so it is left out.
_PITCH_X = (0.0, 0.20, 0.24, 0.28, 0.32, 0.35, 0.38, 0.60)
_PITCH_MIN = (45.0, 45.0, 45.0, 40.0, 32.0, 30.0, 30.0, 30.0)
_PITCH_MAX = (60.0, 60.0, 58.0, 58.0, 58.0, 56.0, 52.0, 52.0)


def interp(x: torch.Tensor, xs, ys) -> torch.Tensor:
    """Piecewise linear interpolation of ys over xs (increasing), clamped at the ends."""
    xs_t = torch.tensor(xs, device=x.device, dtype=x.dtype)
    ys_t = torch.tensor(ys, device=x.device, dtype=x.dtype)
    x = x.clamp(xs_t[0], xs_t[-1])
    i = torch.bucketize(x, xs_t).clamp(1, len(xs) - 1)
    x0, x1, y0, y1 = xs_t[i - 1], xs_t[i], ys_t[i - 1], ys_t[i]
    return y0 + (y1 - y0) * (x - x0) / (x1 - x0)


def pitch_window(
    x: torch.Tensor, xs=_PITCH_X, lows=_PITCH_MIN, highs=_PITCH_MAX
) -> tuple[torch.Tensor, torch.Tensor]:
    """Lowest and highest gripper pitch in radians for a grasp point at distance x."""
    to_rad = math.pi / 180.0
    return interp(x, xs, lows) * to_rad, interp(x, xs, highs) * to_rad


def tool_orientation(pitch: torch.Tensor, yaw: torch.Tensor) -> torch.Tensor:
    """ee_link quaternion (x, y, z, w): tool axis pitched down by `pitch`, turned by yaw."""
    zeros = torch.zeros_like(pitch)
    ref = torch.tensor([[0.0, 0.0, 1.0], [0.0, 1.0, 0.0], [-1.0, 0.0, 0.0]], device=pitch.device)
    q_ref = quat_from_matrix(ref.expand(pitch.shape[0], 3, 3))
    q = quat_mul(quat_from_euler_xyz(zeros, pitch, zeros), q_ref)
    return quat_mul(quat_from_euler_xyz(zeros, zeros, yaw), q)


class CubePoseCommand(UniformPoseCommand):
    """Steps through pregrasp, grasp, lift and place waypoints around the cube."""

    cfg: CubePoseCommandCfg
    varies_orientation = True  # the exporter needs to know the orientation changes

    def __init__(self, cfg: CubePoseCommandCfg, env: ManagerBasedRLEnv):
        super().__init__(cfg, env)
        self.cube = env.scene[cfg.object_name]
        self.kind = torch.zeros(self.num_envs, dtype=torch.long, device=self.device)
        # where the cube stood when the episode began (base frame): it must stay there
        self.cube_start = torch.zeros(self.num_envs, 3, device=self.device)
        self.cube_yaw = torch.zeros(self.num_envs, device=self.device)

    def _env_ids(self, env_ids) -> torch.Tensor:
        if isinstance(env_ids, slice):
            return torch.arange(self.num_envs, device=self.device)[env_ids]
        return torch.as_tensor(env_ids, device=self.device)

    def reset(self, env_ids: Sequence[int] | None = None):
        ids = self._env_ids(slice(None) if env_ids is None else env_ids)
        # the reset events already placed the cube: remember where, in the base frame
        robot = self.robot
        pos_b, quat_b = subtract_frame_transforms(
            robot.data.root_pos_w.torch[ids],
            robot.data.root_quat_w.torch[ids],
            self.cube.data.root_pos_w.torch[ids],
            self.cube.data.root_quat_w.torch[ids],
        )
        table_top = table_top_height(self._env)[ids]
        self.cube_start[ids, :2] = pos_b[:, :2]
        self.cube_start[ids, 2] = table_top + self.cfg.cube_size / 2.0
        self.cube_yaw[ids] = yaw_from_quat_xyzw(quat_b)
        # start with the pregrasp most of the time, sometimes in the middle of the sequence
        # the next waypoint is +1 from these
        first = torch.tensor([PLACE, PLACE, PREGRASP, GRASP], device=self.device)
        pick = torch.randint(0, 4, (len(ids),), device=self.device)
        self.kind[ids] = first[pick]
        return super().reset(ids)

    def _resample_command(self, env_ids):
        ids = self._env_ids(env_ids)
        n = len(ids)
        cfg = self.cfg
        kind = (self.kind[ids] + 1) % 4
        self.kind[ids] = kind
        cube = self.cube_start[ids]

        def uniform(low, high):
            return torch.empty(n, device=self.device).uniform_(low, high)

        # the cube always stands straight, so the gripper always points straight ahead
        yaw = torch.zeros(n, device=self.device)
        # place spot: on the table ahead of the cube, or behind it when ahead would be out of
        # reach (here the cube does not move with the gripper, so the open fingers must miss it).
        # Beside it the fingers (6.9 cm to either side of the gripper centre) would hit the cube,
        # ahead or behind they are only 2.9 cm wide.
        step = uniform(*cfg.place_ahead)
        ahead = cube[:, 0] + step
        behind = cube[:, 0] - step
        ahead_ok = ahead <= cfg.place_x_range[1]
        behind_ok = behind >= cfg.place_x_range[0]
        coin = torch.rand(n, device=self.device) < 0.5
        use_ahead = ahead_ok & (~behind_ok | coin)
        use_ahead |= ~ahead_ok & ~behind_ok  # neither fits: the nearer end of the range
        place_x = torch.where(use_ahead, ahead, behind).clamp(*cfg.place_x_range)
        place_y = (cube[:, 1] + uniform(-cfg.place_spread, cfg.place_spread)).clamp(
            -cfg.place_y_limit, cfg.place_y_limit
        )
        is_place = kind == PLACE
        grasp_x = torch.where(is_place, place_x, cube[:, 0])
        grasp_y = torch.where(is_place, place_y, cube[:, 1])
        # the fingers are 5.8 cm wide in the pitch plane: with the pads at the cube centre their
        # edge would be inside the table, so the pads grip the cube a little above its centre
        spread = torch.where(is_place, uniform(0.0, 0.04), uniform(-0.003, 0.003))
        grasp_z = cube[:, 2] + cfg.grasp_height_offset + spread

        low, high = pitch_window(grasp_x, cfg.pitch_x, cfg.pitch_min, cfg.pitch_max)
        pitch = low + (high - low) * uniform(*cfg.pitch_fraction)
        quat = tool_orientation(pitch, yaw)
        axis = quat_apply(quat, torch.tensor([0.0, 0.0, 1.0], device=self.device).expand(n, 3))

        point = torch.stack([grasp_x, grasp_y, grasp_z], dim=1)  # grasp point (between the pads)
        # near the base the arm has no room to stand back: the distance shrinks to half
        near = ((cube[:, 0] - 0.17) / 0.09).clamp(0.5, 1.0).unsqueeze(1)
        back = uniform(*cfg.pregrasp_distance).unsqueeze(1) * near
        up = uniform(*cfg.lift_height).unsqueeze(1)
        point = torch.where((kind == PREGRASP).unsqueeze(1), point - back * axis, point)
        lift = torch.zeros_like(point)
        lift[:, 2] = up[:, 0]
        point = torch.where((kind == LIFT).unsqueeze(1), point + lift, point)

        self.pose_command_b[ids, :3] = point - cfg.grasp_offset * axis  # ee_link position
        self.pose_command_b[ids, 3:] = quat


@configclass
class CubePoseCommandCfg(UniformPoseCommandCfg):
    class_type: type = CubePoseCommand

    object_name: str = "object"
    cube_size: float = 0.05
    grasp_height_offset: float = 0.012  # m above the cube centre
    grasp_offset: float = 0.02  # finger pads are centred this far beyond ee_link along its z axis
    # back along the tool axis from the grasp
    pregrasp_distance: tuple[float, float] = (0.06, 0.10)
    lift_height: tuple[float, float] = (0.04, 0.08)
    place_ahead: tuple[float, float] = (0.07, 0.11)  # further out (or in) than the cube
    place_x_range: tuple[float, float] = (0.20, 0.38)  # where the place spot can be
    place_spread: float = 0.03  # sideways, either way
    place_y_limit: float = 0.08
    # gripper pitch window (degrees) by grasp point distance, and where in it training picks
    pitch_x: tuple[float, ...] = _PITCH_X
    pitch_min: tuple[float, ...] = _PITCH_MIN
    pitch_max: tuple[float, ...] = _PITCH_MAX
    pitch_fraction: tuple[float, float] = (0.2, 0.8)
