"""Reset events of the Omniman tasks."""

from __future__ import annotations

from pathlib import Path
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
    """Put the cube on the table at a random spot and yaw, outer area and middle area.

    x_range and y_range bound the cube centre (base_link frame, the env origin). A corner_share of
    the resets put it within edge_band of a corner (both x and y near an end of their range), an
    edge_share within edge_band of one edge (x or y near an end, the other anywhere), the rest in
    the middle: more than edge_band from every end of the range.
    z_offset is added to the default height (dropped from just above the highest table).
    """
    asset = env.scene[asset_cfg.name]
    default_pose = asset.data.default_root_pose.torch[env_ids]
    n, device = default_pose.shape[0], asset.device

    x_any = _uniform(*x_range, n, device)
    y_any = _uniform(*y_range, n, device)
    x_mid = _uniform(x_range[0] + edge_band, x_range[1] - edge_band, n, device)
    y_mid = _uniform(y_range[0] + edge_band, y_range[1] - edge_band, n, device)
    x_end = _near_end(*x_range, edge_band, n, device)
    y_end = _near_end(*y_range, edge_band, n, device)
    pick = torch.rand(n, device=device)
    corner = pick < corner_share
    edge = (pick >= corner_share) & (pick < corner_share + edge_share)
    edge_is_x = torch.rand(n, device=device) < 0.5  # near or far edge, else a side edge
    outer = corner | edge
    x = torch.where(corner | (edge & edge_is_x), x_end, torch.where(outer, x_any, x_mid))
    y = torch.where(corner | (edge & ~edge_is_x), y_end, torch.where(outer, y_any, y_mid))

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


_HELD_STATES = {}


def _held_states(path: str, device) -> dict:
    """The start states of the place task (recorded from the pick policy), loaded once."""
    key = (path, str(device))
    if key not in _HELD_STATES:
        import numpy as np

        data = np.load(Path(path))
        _HELD_STATES[key] = {
            "names": [str(n) for n in data["joint_names"]],
            **{
                k: torch.as_tensor(data[k], dtype=torch.float32, device=device)
                for k in data.files
                if k != "joint_names"
            },
        }
    return _HELD_STATES[key]


def reset_to_held_state(
    env: ManagerBasedEnv,
    env_ids: torch.Tensor,
    path: str,
    goal_path: str | None = None,
    goal_share: float = 0.0,
    robot_cfg: SceneEntityCfg = SceneEntityCfg("robot"),
    object_cfg: SceneEntityCfg = SceneEntityCfg("object"),
    table_cfg: SceneEntityCfg = SceneEntityCfg("table"),
):
    """Start where the pick policy stopped: the arm at the pick spot with the cube held.

    Each reset takes one recorded state (arm and finger joints, cube pose, table pose) and
    writes it. `goal_share` of the resets instead start with the arm already at the target,
    holding the cube (`goal_path`, made by inverse kinematics for the target), so letting go at
    the target is something the policy meets from the first step.
    """
    robot = env.scene[robot_cfg.name]
    cube = env.scene[object_cfg.name]
    table = env.scene[table_cfg.name]
    states = _held_states(path, robot.device)
    if isinstance(env_ids, slice):  # the first reset covers every environment
        env_ids = torch.arange(env.num_envs, device=robot.device)[env_ids]
    n = len(env_ids)
    pick = torch.randint(0, states["joint_pos"].shape[0], (n,), device=robot.device)

    # the recorded joint order to the robot's
    order = [states["names"].index(name) for name in robot.joint_names]
    joint_pos = states["joint_pos"][pick][:, order]
    cube_pos = states["cube_pos"][pick]
    cube_quat = states["cube_quat"][pick]
    if goal_path is not None and goal_share > 0.0:
        goal = _held_states(goal_path, robot.device)
        from_goal = torch.rand(n, device=robot.device) < goal_share
        which = torch.randint(0, goal["joint_pos"].shape[0], (n,), device=robot.device)
        goal_order = [goal["names"].index(name) for name in robot.joint_names]
        goal_joints = goal["joint_pos"][which][:, goal_order]
        joint_pos = torch.where(from_goal[:, None], goal_joints, joint_pos)
        cube_pos = torch.where(from_goal[:, None], goal["cube_pos"][which], cube_pos)
        cube_quat = torch.where(from_goal[:, None], goal["cube_quat"][which], cube_quat)
    robot.write_joint_position_to_sim_index(position=joint_pos, env_ids=env_ids)
    robot.write_joint_velocity_to_sim_index(velocity=torch.zeros_like(joint_pos), env_ids=env_ids)

    origins = env.scene.env_origins[env_ids]
    cube_pose = torch.cat([origins + cube_pos, cube_quat], dim=-1)
    cube.write_root_pose_to_sim_index(root_pose=cube_pose, env_ids=env_ids)
    cube.write_root_velocity_to_sim_index(
        root_velocity=torch.zeros(n, 6, device=robot.device), env_ids=env_ids
    )

    # the table as it was when the state was recorded (height and the small tilt of the pick task)
    table_pose = torch.cat(
        [origins + states["table_pos"][pick], states["table_quat"][pick]], dim=-1
    )
    table.write_root_pose_to_sim_index(root_pose=table_pose, env_ids=env_ids)
