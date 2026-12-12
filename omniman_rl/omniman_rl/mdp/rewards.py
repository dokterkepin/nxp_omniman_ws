"""Reward terms for the pick task (reach the object, lift it, carry it to the goal)."""

from __future__ import annotations

from typing import TYPE_CHECKING

import torch

from isaaclab.managers import SceneEntityCfg
from isaaclab.utils.math import combine_frame_transforms, quat_apply

if TYPE_CHECKING:
    from isaaclab.envs import ManagerBasedRLEnv


def _object_height(env: ManagerBasedRLEnv, object_cfg: SceneEntityCfg) -> torch.Tensor:
    obj = env.scene[object_cfg.name]
    return obj.data.root_pos_w.torch[:, 2] - env.scene.env_origins[:, 2]


def table_top_height(env: ManagerBasedRLEnv, table_cfg: SceneEntityCfg = SceneEntityCfg("table")):
    """Height of the table top in the env frame, shape (num_envs,). It changes per episode."""
    table = env.scene[table_cfg.name]
    half = table.cfg.spawn.size[2] / 2.0
    return table.data.root_pos_w.torch[:, 2] - env.scene.env_origins[:, 2] + half


def _lift_threshold(env: ManagerBasedRLEnv, minimal_height: float, above_table: float | None):
    """Height the object centre must pass to count as lifted: fixed, or above the table top."""
    if above_table is None:
        return minimal_height
    return table_top_height(env) + above_table


def grasp_point_w(robot, body_id: int, offset: float) -> torch.Tensor:
    """Point offset metres along the z axis of a body (between the finger pads for ee_link)."""
    pos = robot.data.body_pos_w.torch[:, body_id]
    quat = robot.data.body_quat_w.torch[:, body_id]
    local = torch.zeros_like(pos)
    local[:, 2] = offset
    return pos + quat_apply(quat, local)


def object_ee_distance(
    env: ManagerBasedRLEnv,
    std: float,
    offset: float = 0.0,
    ee_cfg: SceneEntityCfg = SceneEntityCfg("robot", body_names=["ee_link"]),
    object_cfg: SceneEntityCfg = SceneEntityCfg("object"),
) -> torch.Tensor:
    """1 when the grasp point is at the object, falling off with distance (tanh kernel)."""
    robot = env.scene[ee_cfg.name]
    obj = env.scene[object_cfg.name]
    ee_pos = grasp_point_w(robot, ee_cfg.body_ids[0], offset)
    distance = torch.norm(obj.data.root_pos_w.torch - ee_pos, dim=1)
    return 1.0 - torch.tanh(distance / std)


def object_is_lifted(
    env: ManagerBasedRLEnv,
    minimal_height: float = 0.0,
    above_table: float | None = None,
    object_cfg: SceneEntityCfg = SceneEntityCfg("object"),
) -> torch.Tensor:
    """1 while the object is above minimal_height (env frame), or above_table over the table."""
    threshold = _lift_threshold(env, minimal_height, above_table)
    return (_object_height(env, object_cfg) > threshold).float()


def object_goal_distance(
    env: ManagerBasedRLEnv,
    std: float,
    command_name: str,
    minimal_height: float = 0.0,
    above_table: float | None = None,
    robot_cfg: SceneEntityCfg = SceneEntityCfg("robot"),
    object_cfg: SceneEntityCfg = SceneEntityCfg("object"),
) -> torch.Tensor:
    """1 when the lifted object is at the goal, falling off with distance. 0 while not lifted."""
    robot = env.scene[robot_cfg.name]
    obj = env.scene[object_cfg.name]
    goal_b = env.command_manager.get_command(command_name)[:, :3]
    goal_w, _ = combine_frame_transforms(
        robot.data.root_pos_w.torch, robot.data.root_quat_w.torch, goal_b
    )
    distance = torch.norm(goal_w - obj.data.root_pos_w.torch, dim=1)
    lifted = _object_height(env, object_cfg) > _lift_threshold(env, minimal_height, above_table)
    return lifted.float() * (1.0 - torch.tanh(distance / std))


def gripper_object_yaw_alignment(
    env: ManagerBasedRLEnv,
    std: float,
    offset: float = 0.0,
    ee_cfg: SceneEntityCfg = SceneEntityCfg("robot", body_names=["ee_link"]),
    object_cfg: SceneEntityCfg = SceneEntityCfg("object"),
) -> torch.Tensor:
    """1 when the fingers close across two faces of the cube, weighted by closeness to it.

    The fingers close along the y axis of ee_link (the finger joint axis). The cube is the same
    every 90 degrees, so the error is measured modulo 90 degrees with cos(4 * angle).
    A 5 cm cube only fits between the 5.8 cm fingers within about 9 degrees of alignment.
    """
    robot = env.scene[ee_cfg.name]
    obj = env.scene[object_cfg.name]
    quat = robot.data.body_quat_w.torch[:, ee_cfg.body_ids[0]]
    axis = torch.zeros_like(robot.data.body_pos_w.torch[:, ee_cfg.body_ids[0]])
    axis[:, 1] = 1.0
    closing = quat_apply(quat, axis)
    gripper_yaw = torch.atan2(closing[:, 1], closing[:, 0])
    x, y, z, w = obj.data.root_quat_w.torch.unbind(-1)
    cube_yaw = torch.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
    aligned = 0.5 * (1.0 + torch.cos(4.0 * (gripper_yaw - cube_yaw)))
    ee_pos = grasp_point_w(robot, ee_cfg.body_ids[0], offset)
    near = 1.0 - torch.tanh(torch.norm(obj.data.root_pos_w.torch - ee_pos, dim=1) / std)
    return aligned * near


def action_out_of_range(env: ManagerBasedRLEnv, limit: float = 1.0) -> torch.Tensor:
    """Squared amount by which the raw actions exceed [-limit, limit], summed over actions."""
    excess = (env.action_manager.action.abs() - limit).clamp(min=0.0)
    return torch.sum(excess * excess, dim=1)
