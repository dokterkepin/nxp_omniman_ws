"""Observation terms for the pick task."""

from __future__ import annotations

from typing import TYPE_CHECKING

import torch

from isaaclab.managers import SceneEntityCfg
from isaaclab.utils.math import subtract_frame_transforms

if TYPE_CHECKING:
    from isaaclab.envs import ManagerBasedRLEnv


def object_position_in_robot_root_frame(
    env: ManagerBasedRLEnv,
    robot_cfg: SceneEntityCfg = SceneEntityCfg("robot"),
    object_cfg: SceneEntityCfg = SceneEntityCfg("object"),
) -> torch.Tensor:
    """Object position in the robot base frame, shape (num_envs, 3)."""
    robot = env.scene[robot_cfg.name]
    obj = env.scene[object_cfg.name]
    pos_b, _ = subtract_frame_transforms(
        robot.data.root_pos_w.torch, robot.data.root_quat_w.torch, obj.data.root_pos_w.torch
    )
    return pos_b


def yaw_from_quat_xyzw(quat: torch.Tensor) -> torch.Tensor:
    x, y, z, w = quat.unbind(-1)
    return torch.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def object_yaw_mod90_in_robot_root_frame(
    env: ManagerBasedRLEnv,
    robot_cfg: SceneEntityCfg = SceneEntityCfg("robot"),
    object_cfg: SceneEntityCfg = SceneEntityCfg("object"),
) -> torch.Tensor:
    """Cube yaw in the robot base frame as (sin 4*yaw, cos 4*yaw), shape (num_envs, 2).

    A cube looks the same every 90 degrees, so only the yaw modulo 90 degrees is given. On the
    real robot this comes from the ArUco marker on top of the cube.
    """
    robot = env.scene[robot_cfg.name]
    obj = env.scene[object_cfg.name]
    _, quat_b = subtract_frame_transforms(
        robot.data.root_pos_w.torch,
        robot.data.root_quat_w.torch,
        obj.data.root_pos_w.torch,
        obj.data.root_quat_w.torch,
    )
    yaw = yaw_from_quat_xyzw(quat_b)
    return torch.stack([torch.sin(4.0 * yaw), torch.cos(4.0 * yaw)], dim=-1)


def last_action_clipped(env: ManagerBasedRLEnv, limit: float = 1.0) -> torch.Tensor:
    """Last raw action, clipped to [-limit, limit], shape (num_envs, action_dim).

    The arm action only uses clip(a, -1, 1) and the gripper only the sign, so this is all of the
    last action that matters. Unclipped, the raw values fed back into the policy can drift without
    bound (seen: gripper output -50 and rising), which blows up the action rate penalty.
    """
    return env.action_manager.action.clamp(-limit, limit)


def cube_seen_position(env: ManagerBasedRLEnv, command_name: str = "cube") -> torch.Tensor:
    """The cube position as the camera read it once before the pick (base frame), (num_envs, 3)."""
    return env.command_manager.get_term(command_name).cube_seen


def cube_seen_yaw_mod90(env: ManagerBasedRLEnv, command_name: str = "cube") -> torch.Tensor:
    """The cube yaw as read once, as (sin 4*yaw, cos 4*yaw), shape (num_envs, 2)."""
    yaw = env.command_manager.get_term(command_name).yaw_seen
    return torch.stack([torch.sin(4.0 * yaw), torch.cos(4.0 * yaw)], dim=-1)
