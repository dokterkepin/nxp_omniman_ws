"""Velocity limited joint position action.

The action in [-1, 1] is a fraction of the maximum joint speed. It moves a position target by
action * max_velocity * step_dt each environment step, and the actuator PD drive follows that
target. The simulator does not enforce the URDF velocity limit, so this keeps the commanded
motion inside what the real motors accept.
"""

from __future__ import annotations

from collections.abc import Sequence
from typing import TYPE_CHECKING

import torch

from isaaclab.envs.mdp.actions.actions_cfg import JointActionCfg
from isaaclab.envs.mdp.actions.joint_actions import JointAction
from isaaclab.utils import configclass

if TYPE_CHECKING:
    from isaaclab.envs import ManagerBasedEnv


class IntegratedJointPositionAction(JointAction):
    """Integrates the actions into a joint position target, limited by a maximum joint speed."""

    is_graphable = True

    cfg: IntegratedJointPositionActionCfg

    def __init__(self, cfg: IntegratedJointPositionActionCfg, env: ManagerBasedEnv):
        super().__init__(cfg, env)
        self._max_step = cfg.max_velocity * env.step_dt
        self._target = self._asset.data.joint_pos.torch[:, self._joint_ids].clone()

    def process_actions(self, actions: torch.Tensor):
        # called once per environment step, so the target moves once per step
        self._raw_actions[:] = actions
        delta = self._raw_actions.clamp(-1.0, 1.0) * self._max_step
        limits = self._asset.data.soft_joint_pos_limits.torch[:, self._joint_ids]
        self._target.add_(delta)
        self._target.clamp_(min=limits[..., 0], max=limits[..., 1])
        self._processed_actions[:] = self._target

    def apply_actions(self):
        # called every physics step, only reads the target
        self._asset.set_joint_position_target_index(target=self._target, joint_ids=self._joint_ids)

    def reset(self, env_ids: Sequence[int] | None = None) -> None:
        super().reset(env_ids)
        env_ids = slice(None) if env_ids is None else env_ids
        # start from where the joints actually are after the reset event
        self._target[env_ids] = self._asset.data.joint_pos.torch[:, self._joint_ids][env_ids]
        self._processed_actions[env_ids] = self._target[env_ids]


@configclass
class IntegratedJointPositionActionCfg(JointActionCfg):
    """Configuration for :class:`IntegratedJointPositionAction`."""

    class_type: type = IntegratedJointPositionAction

    max_velocity: float = 1.0
    """Joint speed in rad/s (or m/s) reached by an action of 1.0."""
