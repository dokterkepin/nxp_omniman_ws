"""Reset events of the Omniman tasks."""

from __future__ import annotations

from typing import TYPE_CHECKING

import torch

import isaaclab.utils.math as math_utils
from isaaclab.managers import SceneEntityCfg

if TYPE_CHECKING:
    from isaaclab.envs import ManagerBasedEnv


def _uniform(lo: float, hi: float, n: int, device) -> torch.Tensor:
    return lo + (hi - lo) * torch.rand(n, device=device)


def _near_end(lo: float, hi: float, band: float, n: int, device) -> torch.Tensor:
    """A value within band of lo or of hi (either end, half the time each)."""
    at_lo = torch.rand(n, device=device) < 0.5
    inside = band * torch.rand(n, device=device)
    return torch.where(at_lo, lo + inside, hi - inside)


def reset_cube_near_edges(
    env: ManagerBasedEnv,
    env_ids: torch.Tensor,
    x_range: tuple[float, float],
    y_range: tuple[float, float],
    yaw_range: tuple[float, float],
    z_offset: float,
    edge_band: float,
    edge_share: float,
    corner_share: float,
    asset_cfg: SceneEntityCfg = SceneEntityCfg("object"),
):
    """Put the cube on the table at a random spot and yaw, often at its edges and corners.

    x_range and y_range bound the cube centre (base_link frame, the env origin). A corner_share of
    the resets put it within edge_band of a corner (both x and y near an end of their range), an
    edge_share within edge_band of one edge (x or y near an end), the rest anywhere in the range.
    z_offset is added to the default height (dropped from just above the highest table).
    """
    asset = env.scene[asset_cfg.name]
    default_pose = asset.data.default_root_pose.torch[env_ids]
    n, device = default_pose.shape[0], asset.device

    x = _uniform(*x_range, n, device)
    y = _uniform(*y_range, n, device)
    x_end = _near_end(*x_range, edge_band, n, device)
    y_end = _near_end(*y_range, edge_band, n, device)
    pick = torch.rand(n, device=device)
    corner = pick < corner_share
    edge = (pick >= corner_share) & (pick < corner_share + edge_share)
    edge_is_x = torch.rand(n, device=device) < 0.5  # near or far edge, else a side edge
    x = torch.where(corner | (edge & edge_is_x), x_end, x)
    y = torch.where(corner | (edge & ~edge_is_x), y_end, y)

    positions = env.scene.env_origins[env_ids].clone()
    positions[:, 0] += x
    positions[:, 1] += y
    positions[:, 2] += default_pose[:, 2] + z_offset
    yaw = _uniform(*yaw_range, n, device)
    zeros = torch.zeros_like(yaw)
    orientations = math_utils.quat_mul(
        default_pose[:, 3:7], math_utils.quat_from_euler_xyz(zeros, zeros, yaw)
    )
    asset.write_root_pose_to_sim_index(
        root_pose=torch.cat([positions, orientations], dim=-1), env_ids=env_ids
    )
    asset.write_root_velocity_to_sim_index(
        root_velocity=torch.zeros(n, 6, device=device), env_ids=env_ids
    )
