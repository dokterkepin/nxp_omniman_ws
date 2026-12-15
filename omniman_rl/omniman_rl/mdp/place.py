"""Place task terms: a target for the held cube with a set gripper tilt, and rewards for opening
there."""

from __future__ import annotations

from collections.abc import Sequence
from typing import TYPE_CHECKING

import torch

from isaaclab.envs.mdp import UniformPoseCommand, UniformPoseCommandCfg
from isaaclab.managers import ManagerTermBase, RewardTermCfg, SceneEntityCfg
from isaaclab.utils import configclass

from isaaclab.utils.math import combine_frame_transforms, compute_pose_error, quat_apply

from .commands import tool_orientation

if TYPE_CHECKING:
    from isaaclab.envs import ManagerBasedRLEnv


class PlaceTargetCommand(UniformPoseCommand):
    """The place target: where the CUBE centre goes, one of a few spots chosen per episode,
    with the tool axis pitched down by `target_pitch` and turned towards the target,
    as seen from the base. The policy is told the position and that orientation. The held cube sits
    `cube_offset` (in the ee_link frame) from ee_link, so the point between the pads, that offset
    along the gripper as it is, has to end on the goal."""

    cfg: PlaceTargetCommandCfg

    def __init__(self, cfg: PlaceTargetCommandCfg, env: ManagerBasedRLEnv):
        super().__init__(cfg, env)
        self._cube_offset = torch.tensor(cfg.cube_offset, device=self.device)

    def _resample_command(self, env_ids: Sequence[int]):
        if isinstance(env_ids, slice):
            ids = torch.arange(self.num_envs, device=self.device)[env_ids]
        else:
            ids = torch.as_tensor(env_ids, device=self.device)
        n = len(ids)
        targets = torch.tensor(self.cfg.targets, device=self.device)
        index = torch.randint(0, len(targets), (n,), device=self.device)
        point = targets[index]
        self.pose_command_b[ids, :3] = point
        pitch = torch.full((n,), self.cfg.target_pitch, device=self.device)
        yaw = torch.atan2(point[:, 1], point[:, 0])
        self.pose_command_b[ids, 3:] = tool_orientation(pitch, yaw)

    def _compute_error(self) -> tuple[torch.Tensor, torch.Tensor]:
        # the metrics compare the point between the pads (where the held cube is) with the goal
        self.pose_command_w[:, :3], self.pose_command_w[:, 3:] = combine_frame_transforms(
            self.robot.data.root_pos_w.torch,
            self.robot.data.root_quat_w.torch,
            self.pose_command_b[:, :3],
            self.pose_command_b[:, 3:],
        )
        ee_pos = self.robot.data.body_pos_w.torch[:, self.body_idx]
        ee_quat = self.robot.data.body_quat_w.torch[:, self.body_idx]
        pads = ee_pos + quat_apply(ee_quat, self._cube_offset.expand(self.num_envs, 3))
        pos_error = torch.linalg.norm(pads - self.pose_command_w[:, :3], dim=-1)
        _, rot_error = compute_pose_error(
            self.pose_command_w[:, :3], self.pose_command_w[:, 3:], ee_pos, ee_quat
        )
        return pos_error, torch.linalg.norm(rot_error, dim=-1)


@configclass
class PlaceTargetCommandCfg(UniformPoseCommandCfg):
    class_type: type = PlaceTargetCommand

    # the spots the cube can be sent to (x, y, z of its centre); one of them per episode
    targets: tuple = ((0.30, 0.18, 0.22),)
    # where the held cube centre is in the ee_link frame (measured on the pick v4 grasps)
    cube_offset: tuple[float, float, float] = (0.005, 0.0, 0.037)
    # the tool axis pitched down from horizontal (rad), turned towards the target
    target_pitch: float = 0.0


def _open_fraction(
    env: ManagerBasedRLEnv, finger_cfg: SceneEntityCfg, open_value: float, closed_value: float
) -> torch.Tensor:
    """0 with the left finger at its closed position, 1 fully open."""
    robot = env.scene[finger_cfg.name]
    finger = robot.data.joint_pos.torch[:, finger_cfg.joint_ids[0]]
    return ((finger - closed_value) / (open_value - closed_value)).clamp(0.0, 1.0)


def _goal_w(env: ManagerBasedRLEnv, command_name: str) -> tuple[torch.Tensor, torch.Tensor]:
    """The commanded cube goal (position, orientation) in the world frame."""
    robot = env.scene["robot"]
    command = env.command_manager.get_command(command_name)
    return combine_frame_transforms(
        robot.data.root_pos_w.torch, robot.data.root_quat_w.torch, command[:, :3], command[:, 3:7]
    )


def cube_goal_error(
    env: ManagerBasedRLEnv,
    command_name: str,
    object_cfg: SceneEntityCfg = SceneEntityCfg("object"),
) -> torch.Tensor:
    """Distance (m) from the cube centre to the cube goal."""
    goal, _ = _goal_w(env, command_name)
    return torch.norm(env.scene[object_cfg.name].data.root_pos_w.torch - goal, dim=1)


def cube_goal_error_tanh(
    env: ManagerBasedRLEnv,
    std: float,
    command_name: str,
    object_cfg: SceneEntityCfg = SceneEntityCfg("object"),
) -> torch.Tensor:
    """1 with the cube at the goal, falling to 0 over about `std` metres."""
    return 1.0 - torch.tanh(cube_goal_error(env, command_name, object_cfg) / std)


def hold_cube_at_goal(
    env: ManagerBasedRLEnv,
    std: float,
    command_name: str,
    joint_cfg: SceneEntityCfg,
    object_cfg: SceneEntityCfg = SceneEntityCfg("object"),
) -> torch.Tensor:
    """The cube at its goal and the arm standing still."""
    robot = env.scene[joint_cfg.name]
    speed = torch.norm(robot.data.joint_vel.torch[:, joint_cfg.joint_ids], dim=1)
    return cube_goal_error_tanh(env, std, command_name, object_cfg) * torch.exp(-speed / 0.1)


def _target_distance(
    env: ManagerBasedRLEnv, command_name: str, asset_cfg: SceneEntityCfg
) -> torch.Tensor:
    """Distance (m) from the point between the pads (`cube_offset` along the gripper as it is,
    where a held cube sits) to the cube goal."""
    goal, _ = _goal_w(env, command_name)
    offset = torch.tensor(
        env.command_manager.get_term(command_name).cfg.cube_offset, device=goal.device
    ).expand_as(goal)
    robot = env.scene[asset_cfg.name]
    ee = robot.data.body_pos_w.torch[:, asset_cfg.body_ids[0]]
    quat = robot.data.body_quat_w.torch[:, asset_cfg.body_ids[0]]
    return torch.norm(ee + quat_apply(quat, offset) - goal, dim=1)


def _cube_free(
    env: ManagerBasedRLEnv,
    asset_cfg: SceneEntityCfg,
    grasp_offset: float,
    free_distance: float,
    object_cfg: SceneEntityCfg = SceneEntityCfg("object"),
) -> torch.Tensor:
    """1 once the cube is farther than `free_distance` from the point between the pads: it has
    dropped out of the gripper. A cube still stuck in the open gripper is not released."""
    from .rewards import grasp_point_w

    robot = env.scene[asset_cfg.name]
    pads = grasp_point_w(robot, asset_cfg.body_ids[0], grasp_offset)
    cube = env.scene[object_cfg.name].data.root_pos_w.torch
    return (torch.norm(cube - pads, dim=1) > free_distance).float()


def opened_early(
    env: ManagerBasedRLEnv,
    command_name: str,
    distance: float,
    open_value: float,
    closed_value: float,
    asset_cfg: SceneEntityCfg,
    finger_cfg: SceneEntityCfg,
) -> torch.Tensor:
    """1 with the gripper open and ee_link farther than `distance` from the target."""
    far = _target_distance(env, command_name, asset_cfg) > distance
    return far.float() * _open_fraction(env, finger_cfg, open_value, closed_value)


def released_at_target(
    env: ManagerBasedRLEnv,
    command_name: str,
    distance: float,
    open_value: float,
    closed_value: float,
    asset_cfg: SceneEntityCfg,
    finger_cfg: SceneEntityCfg,
    grasp_offset: float,
    free_distance: float,
) -> torch.Tensor:
    """1 with the gripper open, the cube out of it, and the CUBE within `distance` of the goal."""
    near = cube_goal_error(env, command_name) < distance
    free = _cube_free(env, asset_cfg, grasp_offset, free_distance)
    return near.float() * free * _open_fraction(env, finger_cfg, open_value, closed_value)


def cube_placed(
    env: ManagerBasedRLEnv,
    command_name: str,
    distance: float,
    open_value: float,
    closed_value: float,
    asset_cfg: SceneEntityCfg,
    finger_cfg: SceneEntityCfg,
    grasp_offset: float,
    free_distance: float,
) -> torch.Tensor:
    """True once the cube is let go at the goal: out of the open gripper, within `distance`."""
    return (
        released_at_target(
            env, command_name, distance, open_value, closed_value, asset_cfg, finger_cfg,
            grasp_offset, free_distance,
        )
        > 0.5
    )


def opening_near_goal(
    env: ManagerBasedRLEnv,
    command_name: str,
    std: float,
    open_value: float,
    closed_value: float,
    finger_cfg: SceneEntityCfg,
) -> torch.Tensor:
    """The gripper opening (0 to 1) while the CUBE is near the goal: (1 - tanh(distance / std))
    times the open fraction. Pays for starting to open at the goal, before the cube has dropped."""
    near = 1.0 - torch.tanh(cube_goal_error(env, command_name) / std)
    return near * _open_fraction(env, finger_cfg, open_value, closed_value)


def released_near_target(
    env: ManagerBasedRLEnv,
    command_name: str,
    scale: float,
    open_value: float,
    closed_value: float,
    asset_cfg: SceneEntityCfg,
    finger_cfg: SceneEntityCfg,
    grasp_offset: float,
    free_distance: float,
) -> torch.Tensor:
    """The open fraction once the cube has dropped out, scaled by how close the CUBE is to the
    goal: 1 at the goal, falling in a straight line to 0 at `scale` metres away."""
    near = 1.0 - (cube_goal_error(env, command_name) / scale).clamp(0.0, 1.0)
    free = _cube_free(env, asset_cfg, grasp_offset, free_distance)
    return near * free * _open_fraction(env, finger_cfg, open_value, closed_value)


def _cube_bottom_above_table(
    env: ManagerBasedRLEnv, cube_height: float, object_cfg: SceneEntityCfg
) -> torch.Tensor:
    from .rewards import table_top_height

    cube = env.scene[object_cfg.name].data.root_pos_w.torch
    return cube[:, 2] - env.scene.env_origins[:, 2] - cube_height / 2.0 - table_top_height(env)


def cube_pressed_into_table(
    env: ManagerBasedRLEnv,
    margin: float,
    cube_height: float,
    asset_cfg: SceneEntityCfg,
    grasp_offset: float,
    free_distance: float,
    object_cfg: SceneEntityCfg = SceneEntityCfg("object"),
) -> torch.Tensor:
    """Metres the cube bottom is pressed below the table top (beyond `margin`) while the gripper
    still holds it: the arm pushes the cube down into the table. A released cube that falls past
    the table edge to the floor is below the table top too, but that is no pressing."""
    depth = (-_cube_bottom_above_table(env, cube_height, object_cfg) - margin).clamp(min=0.0)
    held = 1.0 - _cube_free(env, asset_cfg, grasp_offset, free_distance)
    return depth * held


def cube_dragged_on_table(
    env: ManagerBasedRLEnv,
    on_table: float,
    cube_height: float,
    object_cfg: SceneEntityCfg = SceneEntityCfg("object"),
) -> torch.Tensor:
    """Sideways speed (m/s) of the cube while it is still on the table (bottom within `on_table`
    of the table top): it must be lifted, not dragged."""
    cube = env.scene[object_cfg.name]
    speed = torch.norm(cube.data.root_lin_vel_w.torch[:, :2], dim=1)
    low = _cube_bottom_above_table(env, cube_height, object_cfg) < on_table
    return speed * low.float()


def gripper_flip(env: ManagerBasedRLEnv, action_index: int = 6) -> torch.Tensor:
    """1 on a step where the gripper command changes sign (open to close or back): jitter."""
    now = env.action_manager.action[:, action_index] > 0.0
    before = env.action_manager.prev_action[:, action_index] > 0.0
    return (now != before).float()


def cube_lifted(
    env: ManagerBasedRLEnv,
    height: float,
    cube_height: float,
    object_cfg: SceneEntityCfg = SceneEntityCfg("object"),
) -> torch.Tensor:
    """0 with the cube on the table, rising to 1 with its bottom `height` metres above the table:
    carrying the cube clear of the table, so it is never pressed or dragged."""
    above = _cube_bottom_above_table(env, cube_height, object_cfg)
    return (above / height).clamp(0.0, 1.0)


class RegressFromBest(ManagerTermBase):
    """How far (m) the cube is from its goal beyond the nearest it has been to it so far in the
    episode, less `margin`: once the cube has got near, going back out costs. Use a negative
    weight. The nearest point is kept per episode, so the cost never relaxes."""

    def __init__(self, cfg: RewardTermCfg, env: ManagerBasedRLEnv):
        super().__init__(cfg, env)
        self._best = torch.full((env.num_envs,), float("inf"), device=env.device)

    def reset(self, env_ids=None):
        if env_ids is None:
            self._best[:] = float("inf")
        else:
            self._best[env_ids] = float("inf")

    def __call__(
        self,
        env: ManagerBasedRLEnv,
        command_name: str,
        margin: float,
        object_cfg: SceneEntityCfg = SceneEntityCfg("object"),
    ) -> torch.Tensor:
        distance = cube_goal_error(env, command_name, object_cfg)
        self._best = torch.minimum(self._best, distance)
        return (distance - self._best - margin).clamp(min=0.0)


class StalledAwayFromGoal(ManagerTermBase):
    """The cube has stopped getting nearer to its goal. The nearest it has been is kept per
    episode; every step it fails to beat that by `min_gain` metres adds to a count, which resets
    when it does. After `grace` steps the cost rises to 1 over `ramp` more steps. Not counted
    once the cube is within `exempt` of the goal (it is there). Use a negative weight: staying
    at one distance, short of the goal, costs more the longer it goes on."""

    def __init__(self, cfg: RewardTermCfg, env: ManagerBasedRLEnv):
        super().__init__(cfg, env)
        self._best = torch.full((env.num_envs,), float("inf"), device=env.device)
        self._since = torch.zeros(env.num_envs, device=env.device)

    def reset(self, env_ids=None):
        if env_ids is None:
            self._best[:] = float("inf")
            self._since[:] = 0.0
        else:
            self._best[env_ids] = float("inf")
            self._since[env_ids] = 0.0

    def __call__(
        self,
        env: ManagerBasedRLEnv,
        command_name: str,
        min_gain: float,
        grace: int,
        ramp: int,
        exempt: float,
        object_cfg: SceneEntityCfg = SceneEntityCfg("object"),
    ) -> torch.Tensor:
        distance = cube_goal_error(env, command_name, object_cfg)
        gained = distance < self._best - min_gain
        first = torch.isinf(self._best)
        self._best = torch.where(gained | first, distance, self._best)
        self._since = torch.where(gained | first, torch.zeros_like(self._since), self._since + 1.0)
        cost = ((self._since - grace) / ramp).clamp(0.0, 1.0)
        return cost * (distance > exempt).float()


class DwellNearTarget(ManagerTermBase):
    """Waiting with the cube still in the gripper after it first got near the goal: 0 for the
    first `grace` steps, then rising to 1 over `ramp` more steps. The clock never resets, so
    swinging in and out of the circle does not help; it stops when the cube is let go. Use a
    small negative weight: it only nudges the policy to let go instead of waiting."""

    def __init__(self, cfg: RewardTermCfg, env: ManagerBasedRLEnv):
        super().__init__(cfg, env)
        self._count = torch.zeros(env.num_envs, device=env.device)
        self._started = torch.zeros(env.num_envs, dtype=torch.bool, device=env.device)

    def reset(self, env_ids=None):
        if env_ids is None:
            self._count[:] = 0.0
            self._started[:] = False
        else:
            self._count[env_ids] = 0.0
            self._started[env_ids] = False

    def __call__(
        self,
        env: ManagerBasedRLEnv,
        command_name: str,
        asset_cfg: SceneEntityCfg,
        distance: float,
        grace: int,
        ramp: int,
        free_distance: float,
        grasp_offset: float,
    ) -> torch.Tensor:
        near = cube_goal_error(env, command_name) < distance
        held = _cube_free(env, asset_cfg, grasp_offset, free_distance) < 0.5
        self._started |= near & held
        running = self._started & held
        self._count = torch.where(running, self._count + 1.0, torch.zeros_like(self._count))
        return ((self._count - grace) / ramp).clamp(0.0, 1.0)


def moving_after_release(
    env: ManagerBasedRLEnv,
    speed: float,
    open_value: float,
    closed_value: float,
    asset_cfg: SceneEntityCfg,
    finger_cfg: SceneEntityCfg,
    joint_cfg: SceneEntityCfg,
    grasp_offset: float,
    free_distance: float,
) -> torch.Tensor:
    """After the release (the gripper open and the cube dropped out of it): 1 with the arm joints
    moving at `speed` (rad/s, all together) or faster. The arm stays still once it let go."""
    robot = env.scene[joint_cfg.name]
    moving = torch.norm(robot.data.joint_vel.torch[:, joint_cfg.joint_ids], dim=1)
    free = _cube_free(env, asset_cfg, grasp_offset, free_distance)
    return (moving / speed).clamp(0.0, 1.0) * free * _open_fraction(
        env, finger_cfg, open_value, closed_value
    )


def speed_near_goal(
    env: ManagerBasedRLEnv,
    command_name: str,
    asset_cfg: SceneEntityCfg,
    joint_cfg: SceneEntityCfg,
    distance: float,
    speed: float,
    free_distance: float,
    grasp_offset: float,
) -> torch.Tensor:
    """The arm moving while the held cube is within `distance` of its goal: 1 at `speed` (rad/s,
    all joints together) or faster. Swinging around the goal costs a little."""
    near = cube_goal_error(env, command_name) < distance
    held = _cube_free(env, asset_cfg, grasp_offset, free_distance) < 0.5
    robot = env.scene[joint_cfg.name]
    moving = torch.norm(robot.data.joint_vel.torch[:, joint_cfg.joint_ids], dim=1)
    return (moving / speed).clamp(0.0, 1.0) * (near & held).float()
