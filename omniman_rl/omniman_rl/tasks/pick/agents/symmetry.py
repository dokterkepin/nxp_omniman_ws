"""Left-right mirror of the pick task, for symmetry data augmentation in PPO.

The arm is (nearly) the same mirrored across its x-z plane: a pick on the right, mirrored, is a
pick on the left. Every training sample is used twice, as it is and mirrored, so what the policy
learns on one side of the table it learns on the other side too.

Mirrored (y -> -y): the yaw joints turn the other way (position, speed and action negated), the
pitch joints and the gripper stay the same, the cube y is negated and so is its yaw (sin 4*yaw
negated, cos 4*yaw kept). The home pose has every yaw joint at 0, so it is its own mirror.
"""

from __future__ import annotations

import torch

YAW_JOINTS = ("shoulder_yaw_joint", "arm_yaw_joint", "palm_yaw_joint")
# observation layout of the pick task (25): arm joint pos (6), arm joint vel (6), finger (1),
# cube position seen (3), sin/cos of 4 x cube yaw (2), last actions (6 arm + 1 gripper)
_OBS_SIZE = 25
# the links are offset a little sideways, so a mirrored joint pose puts the gripper 5.4 mm to the
# right of the exact mirror image on average (forward kinematics, 2-5 mm spread over poses); the
# mirrored cube is moved the same way so the gripper and the cube keep their relative position
MIRROR_Y_SHIFT = -0.0054
_CACHE: dict = {}


def _id_list(ids, count: int = 0) -> list:
    if isinstance(ids, slice):
        return list(range(count))[ids]
    return ids.tolist() if hasattr(ids, "tolist") else list(ids)


def _yaw_signs(env) -> torch.Tensor:
    """+1 for a pitch joint, -1 for a yaw joint, in the order of the arm action."""
    if "signs" not in _CACHE:
        base = env.unwrapped
        term = base.action_manager.get_term("arm_action")
        robot = base.scene["robot"]
        names = [robot.joint_names[int(i)] for i in _id_list(term._joint_ids)]
        obs_cfg = base.observation_manager._group_obs_term_cfgs["policy"][0]
        obs_ids = obs_cfg.params["asset_cfg"].joint_ids
        obs_names = [robot.joint_names[int(i)] for i in _id_list(obs_ids, len(robot.joint_names))]
        if list(obs_names)[: len(names)] != names:
            raise RuntimeError(f"arm joint order differs: action {names}, observation {obs_names}")
        signs = [-1.0 if name in YAW_JOINTS else 1.0 for name in names]
        _CACHE["signs"] = torch.tensor(signs, device=base.device)
    return _CACHE["signs"]


def _mirror_obs(obs: torch.Tensor, s: torch.Tensor) -> torch.Tensor:
    m = obs.clone()
    m[:, 0:6] *= s  # joint positions (relative to home)
    m[:, 6:12] *= s  # joint speeds
    m[:, 14] = -obs[:, 14] + MIRROR_Y_SHIFT  # cube y
    m[:, 16] *= -1.0  # sin(4 * cube yaw)
    m[:, 18:24] *= s  # last arm actions
    return m


def _mirror_actions(actions: torch.Tensor, s: torch.Tensor) -> torch.Tensor:
    m = actions.clone()
    m[:, 0:6] *= s
    return m


def mirror_left_right(env, obs=None, actions=None):
    """Return the samples followed by their mirror images (batch doubled)."""
    s = _yaw_signs(env)
    obs_aug = None
    if obs is not None:
        mirrored = obs.clone()
        for key in mirrored.keys():
            if mirrored[key].shape[-1] != _OBS_SIZE:
                raise RuntimeError(f"observation '{key}' has {mirrored[key].shape[-1]} values")
            mirrored[key] = _mirror_obs(obs[key], s)
        obs_aug = torch.cat([obs, mirrored], dim=0)
    actions_aug = None
    if actions is not None:
        actions_aug = torch.cat([actions, _mirror_actions(actions, s)], dim=0)
    return obs_aug, actions_aug
