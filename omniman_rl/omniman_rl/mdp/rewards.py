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


def object_lifted_in_gripper(
    env: ManagerBasedRLEnv,
    above_table: float,
    offset: float,
    max_distance: float = 0.03,
    ee_cfg: SceneEntityCfg = SceneEntityCfg("robot", body_names=["ee_link"]),
    object_cfg: SceneEntityCfg = SceneEntityCfg("object"),
) -> torch.Tensor:
    """1 while the cube is lifted and between the finger pads (not falling or thrown)."""
    robot = env.scene[ee_cfg.name]
    obj = env.scene[object_cfg.name]
    pads = grasp_point_w(robot, ee_cfg.body_ids[0], offset)
    near = torch.norm(obj.data.root_pos_w.torch - pads, dim=1) < max_distance
    return (object_is_lifted(env, above_table=above_table) > 0.5) & near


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


def _cube_start(env: ManagerBasedRLEnv, command_name: str) -> torch.Tensor:
    return env.command_manager.get_term(command_name).cube_start


def object_displacement(
    env: ManagerBasedRLEnv,
    command_name: str = "ee_pose",
    object_cfg: SceneEntityCfg = SceneEntityCfg("object"),
) -> torch.Tensor:
    """How far the cube has moved on the table since the episode began (metres, sideways)."""
    obj = env.scene[object_cfg.name]
    pos = obj.data.root_pos_w.torch - env.scene.env_origins
    return torch.norm(pos[:, :2] - _cube_start(env, command_name)[:, :2], dim=1)


def object_pushed_penalty(
    env: ManagerBasedRLEnv, tolerance: float = 0.003, command_name: str = "ee_pose"
) -> torch.Tensor:
    """Grows with every centimetre the cube is pushed away; the first millimetres are free."""
    return (object_displacement(env, command_name) - tolerance).clamp(min=0.0)


def object_pushed(
    env: ManagerBasedRLEnv, threshold: float = 0.04, command_name: str = "ee_pose"
) -> torch.Tensor:
    """Termination: the cube was pushed away."""
    return object_displacement(env, command_name) > threshold


def _on_table(env: ManagerBasedRLEnv, above_table: float, object_cfg: SceneEntityCfg):
    return _object_height(env, object_cfg) < _lift_threshold(env, 0.0, above_table)


def object_pushed_on_table_penalty(
    env: ManagerBasedRLEnv,
    tolerance: float,
    above_table: float,
    command_name: str,
    object_cfg: SceneEntityCfg = SceneEntityCfg("object"),
) -> torch.Tensor:
    """Like object_pushed_penalty, but only while the cube is still on the table."""
    pushed = (object_displacement(env, command_name) - tolerance).clamp(min=0.0)
    return pushed * _on_table(env, above_table, object_cfg).float()


def object_pushed_on_table(
    env: ManagerBasedRLEnv,
    threshold: float,
    above_table: float,
    command_name: str,
    object_cfg: SceneEntityCfg = SceneEntityCfg("object"),
) -> torch.Tensor:
    """Termination: the cube was pushed away along the table."""
    pushed = object_displacement(env, command_name) > threshold
    return pushed & _on_table(env, above_table, object_cfg)


def orientation_angle_error(
    env: ManagerBasedRLEnv, command_name: str, asset_cfg: SceneEntityCfg
) -> torch.Tensor:
    """Angle (rad) between the body and the commanded orientation: a steady slope."""
    from isaaclab.envs.mdp import orientation_command_error

    return orientation_command_error(env, command_name, asset_cfg)


def orientation_tracking_tanh(
    env: ManagerBasedRLEnv, std: float, command_name: str, asset_cfg: SceneEntityCfg
) -> torch.Tensor:
    """1 when the body has the commanded orientation, falling off with the angle error (rad)."""
    from isaaclab.envs.mdp import orientation_command_error

    return 1.0 - torch.tanh(orientation_command_error(env, command_name, asset_cfg) / std)


def pose_hold(
    env: ManagerBasedRLEnv,
    std: float,
    command_name: str,
    asset_cfg: SceneEntityCfg,
    joint_cfg: SceneEntityCfg,
) -> torch.Tensor:
    """Reward being at the goal and standing still there (the robot waits at every waypoint)."""
    from isaaclab.envs.mdp import position_command_error

    robot = env.scene[joint_cfg.name]
    speed = torch.norm(robot.data.joint_vel.torch[:, joint_cfg.joint_ids], dim=1)
    at_goal = 1.0 - torch.tanh(position_command_error(env, command_name, asset_cfg) / std)
    return at_goal * torch.exp(-speed / 0.1)


_GRIPPER_POINTS: dict = {}


def gripper_table_clearance(
    env: ManagerBasedRLEnv,
    table_cfg: SceneEntityCfg = SceneEntityCfg("table"),
    robot_cfg: SceneEntityCfg = SceneEntityCfg("robot"),
) -> torch.Tensor:
    """Height of the lowest point of the fingers, palm and wrist above the table top (m).

    Negative means a part is inside the table. Shape (num_envs,).
    """
    from isaaclab.utils.math import quat_apply

    from .gripper_points import POINTS

    robot = env.scene[robot_cfg.name]
    if "ids" not in _GRIPPER_POINTS:
        ids = [robot.body_names.index(name) for name in POINTS]
        counts = [len(p) for p in POINTS.values()]
        _GRIPPER_POINTS["ids"] = torch.tensor(ids, device=env.device)
        _GRIPPER_POINTS["counts"] = counts
        _GRIPPER_POINTS["points"] = [
            torch.as_tensor(p, dtype=torch.float32, device=env.device) for p in POINTS.values()
        ]
    pos = robot.data.body_pos_w.torch
    quat = robot.data.body_quat_w.torch
    lowest = []
    for i, pts in zip(_GRIPPER_POINTS["ids"].tolist(), _GRIPPER_POINTS["points"]):
        n = pos.shape[0]
        q = quat[:, i].unsqueeze(1).expand(n, len(pts), 4).reshape(-1, 4)
        p = pts.unsqueeze(0).expand(n, len(pts), 3).reshape(-1, 3)
        world = quat_apply(q, p).reshape(n, len(pts), 3) + pos[:, i].unsqueeze(1)
        lowest.append(world[..., 2].min(dim=1).values)
    z = torch.stack(lowest, dim=1).min(dim=1).values
    return z - env.scene.env_origins[:, 2] - table_top_height(env, table_cfg)


def table_touch_penalty(env: ManagerBasedRLEnv, margin: float = 0.002) -> torch.Tensor:
    """Grows with every millimetre the gripper is closer to the table than `margin`."""
    return (margin - gripper_table_clearance(env)).clamp(min=0.0)


def table_pressed(env: ManagerBasedRLEnv, depth: float = 0.008) -> torch.Tensor:
    """Termination: the gripper is pushed `depth` into the table."""
    return gripper_table_clearance(env) < -depth


def grasp_point_reach(
    env: ManagerBasedRLEnv,
    std: float,
    height: float,
    offset: float,
    ee_cfg: SceneEntityCfg = SceneEntityCfg("robot", body_names=["ee_link"]),
    object_cfg: SceneEntityCfg = SceneEntityCfg("object"),
) -> torch.Tensor:
    """1 when the finger pad centre is at the grasp point (the cube centre, `height` higher: the
    finger edge must stay out of the table), falling off with distance (tanh kernel)."""
    return 1.0 - torch.tanh(_grasp_distance(env, height, offset, ee_cfg, object_cfg) / std)


def grasp_point_distance(
    env: ManagerBasedRLEnv,
    height: float,
    offset: float,
    ee_cfg: SceneEntityCfg = SceneEntityCfg("robot", body_names=["ee_link"]),
    object_cfg: SceneEntityCfg = SceneEntityCfg("object"),
) -> torch.Tensor:
    """Distance (m) of the finger pad centre to the grasp point: a penalty that never goes flat."""
    return _grasp_distance(env, height, offset, ee_cfg, object_cfg)


def _grasp_distance(env, height, offset, ee_cfg, object_cfg):
    robot = env.scene[ee_cfg.name]
    obj = env.scene[object_cfg.name]
    pads = grasp_point_w(robot, ee_cfg.body_ids[0], offset)
    point = obj.data.root_pos_w.torch.clone()
    point[:, 2] += height
    return torch.norm(point - pads, dim=1)


def moving_at_cube(
    env: ManagerBasedRLEnv,
    distance: float,
    height: float,
    offset: float,
    asset_cfg: SceneEntityCfg = SceneEntityCfg("robot"),
    ee_cfg: SceneEntityCfg = SceneEntityCfg("robot", body_names=["ee_link"]),
    object_cfg: SceneEntityCfg = SceneEntityCfg("object"),
) -> torch.Tensor:
    """Arm motion (squared joint speeds plus a quarter of the squared arm actions) while the pads
    are within `distance` of the grasp point: once there it should stay still."""
    robot = env.scene[asset_cfg.name]
    arm = env.action_manager.get_term("arm_action")
    ids = arm._joint_ids
    speed = (robot.data.joint_vel.torch[:, ids] ** 2).sum(dim=1)
    command = (env.action_manager.action[:, : len(ids)] ** 2).sum(dim=1)
    near = _grasp_distance(env, height, offset, ee_cfg, object_cfg) < distance
    return (speed + 0.25 * command) * near.float()


def moving_when_held(
    env: ManagerBasedRLEnv,
    command_name: str,
    asset_cfg: SceneEntityCfg = SceneEntityCfg("robot"),
) -> torch.Tensor:
    """Motion of every joint (squared speeds, fingers too, plus squared arm actions) while the
    cube is held: after the grasp the whole arm should stand still."""
    robot = env.scene[asset_cfg.name]
    speed = (robot.data.joint_vel.torch ** 2).sum(dim=1)
    arm = env.action_manager.get_term("arm_action")
    command = (env.action_manager.action[:, : len(arm._joint_ids)] ** 2).sum(dim=1)
    held = env.command_manager.get_term(command_name).held()
    return (speed + 0.25 * command) * held.float()


def closed_at_cube(
    env: ManagerBasedRLEnv,
    command_name: str,
    height: float,
    offset: float,
    distance: float,
    open_value: float,
    closed_value: float,
    ee_cfg: SceneEntityCfg = SceneEntityCfg("robot", body_names=["ee_link"]),
    object_cfg: SceneEntityCfg = SceneEntityCfg("object"),
) -> torch.Tensor:
    """1 while the gripper is commanded closed with the pads at the grasp point. Closing anywhere
    else earns nothing, so it is not worth closing early or while hovering."""
    near = _grasp_distance(env, height, offset, ee_cfg, object_cfg) < distance
    command = env.action_manager.get_term("gripper_action").processed_actions[:, 0].abs()
    is_closed = command < 0.5 * (abs(open_value) + abs(closed_value))
    return (near & is_closed).float()


def gripper_moved_early(
    env: ManagerBasedRLEnv,
    height: float,
    offset: float,
    distance: float,
    open_value: float,
    closed_value: float,
    max_speed: float | None = None,
    ee_cfg: SceneEntityCfg = SceneEntityCfg("robot", body_names=["ee_link"]),
    object_cfg: SceneEntityCfg = SceneEntityCfg("object"),
) -> torch.Tensor:
    """1 while the pads are still farther than `distance` from the grasp point and the gripper is
    not resting open: it is commanded closed, or its open/close command just changed. Before it
    reaches the cube the gripper has to stay open and still (no jitter, no early grab).

    With max_speed, a change of the open/close command also counts while any arm joint moves
    faster than max_speed rad/s: the arm has to stop at the cube before the gripper closes.
    (Staying closed while the arm lifts is not punished.)"""
    far = _grasp_distance(env, height, offset, ee_cfg, object_cfg) > distance
    action = env.action_manager.action[:, 6]
    previous = env.action_manager.prev_action[:, 6]
    changed = (action < 0) != (previous < 0)
    command = env.action_manager.get_term("gripper_action").processed_actions[:, 0].abs()
    is_closed = command < 0.5 * (abs(open_value) + abs(closed_value))
    early = far & (changed | is_closed)
    if max_speed is not None:
        arm = env.action_manager.get_term("arm_action")
        speed = env.scene["robot"].data.joint_vel.torch[:, arm._joint_ids].abs().max(dim=1).values
        early = early | (changed & (speed > max_speed))
    return early.float()


def closed_on_nothing(
    env: ManagerBasedRLEnv, command_name: str, below: float, open_value: float, closed_value: float
) -> torch.Tensor:
    """1 while the gripper is closed and the fingers went in further than a cube allows."""
    term = env.command_manager.get_term(command_name)
    command = env.action_manager.get_term("gripper_action").processed_actions[:, 0].abs()
    is_closed = command < 0.5 * (abs(open_value) + abs(closed_value))
    finger = term.robot.data.joint_pos.torch[:, term.finger_idx]
    return (is_closed & (finger < below)).float()


def cube_lifted_while_held(
    env: ManagerBasedRLEnv,
    command_name: str,
    height: float,
    max_height: float,
    start: float = 0.003,
    object_cfg: SceneEntityCfg = SceneEntityCfg("object"),
) -> torch.Tensor:
    """While the cube is held: 0 at `start` metres of lift, 1 at `height`, then back down to 0 at
    `max_height` (a small lift is wanted, not a high one)."""
    term = env.command_manager.get_term(command_name)
    obj = env.scene[object_cfg.name]
    z = obj.data.root_pos_w.torch[:, 2] - env.scene.env_origins[:, 2]
    lift = z - term.cube_start[:, 2]
    up = ((lift - start) / (height - start)).clamp(0.0, 1.0)
    down = ((max_height - lift) / (max_height - height)).clamp(0.0, 1.0)
    return term.held().float() * torch.minimum(up, down)


def cube_dropped(env: ManagerBasedRLEnv, command_name: str, fallen: float = 0.002) -> torch.Tensor:
    """Termination: the cube was lifted in the gripper and is now back down and not held."""
    term = env.command_manager.get_term(command_name)
    return term.lifted_once & ~term.held() & (term.lift() < fallen)


def cube_held(
    env: ManagerBasedRLEnv, command_name: str, table_ramp: float = 0.0
) -> torch.Tensor:
    """1 while the cube is held (between the pads, fingers stopped on it).

    With table_ramp > 0 the reward fades out as the gripper gets lower than table_ramp above the
    table top: full at table_ramp or higher, zero at the table top or below. Holding the cube
    with the fingers pressed on the table earns nothing.
    """
    held = env.command_manager.get_term(command_name).held().float()
    if table_ramp > 0.0:
        held = held * (gripper_table_clearance(env) / table_ramp).clamp(0.0, 1.0)
    return held
