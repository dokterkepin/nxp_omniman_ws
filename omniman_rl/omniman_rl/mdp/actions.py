"""Velocity limited joint position action.

The action in [-1, 1] is a fraction of the maximum joint speed. It moves a position target by
action * max_velocity * step_dt each environment step, and the actuator PD drive follows that
target. The simulator does not enforce the URDF velocity limit, so this keeps the commanded
motion inside what the real motors accept.

The real arm follows its command late (measured 0.11 to 0.18 s). With lag_range the target the
actuators get is a first order low pass of the integrated target, with a time constant picked
per environment at every reset, so the policy learns to work with a slow arm.

Noise on the arm's motion (both zero by default): velocity_noise adds a random speed to every joint
at every step, and acceleration_noise makes a slowly drifting speed (a random walk of the speed,
pulled back to zero). The policy cannot see them, it can only correct for them from the joint
position and velocity it reads, so a policy that only works by luck on a perfect arm does not pass.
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
        self._applied = self._target.clone()  # what the actuators get: the target, lagged
        self._tau = torch.zeros(env.num_envs, 1, device=env.device)
        self._lag_range = cfg.lag_range
        self._step_dt = env.step_dt
        self._sample_lag(slice(None))
        self._velocity_noise = cfg.velocity_noise
        self._acceleration_noise = cfg.acceleration_noise
        self._drift = torch.zeros_like(self._target)  # rad/s, drifts with the acceleration noise
        # joints the policy does not control, held at a fixed position (the open gripper)
        hold_ids, _ = self._asset.find_joints(cfg.hold_joints, preserve_order=True, as_proxy=True)
        self._hold_ids = hold_ids.torch  # a tensor that lives as long as the action term
        self._hold_target = torch.tensor(
            [cfg.hold_positions], dtype=torch.float32, device=env.device
        ).repeat(env.num_envs, 1)

    def process_actions(self, actions: torch.Tensor):
        # called once per environment step, so the target moves once per step
        self._raw_actions[:] = actions
        speed = self._raw_actions.clamp(-1.0, 1.0) * self._max_step / self._step_dt
        if self._velocity_noise > 0.0:
            speed = speed + self._velocity_noise * torch.randn_like(speed)
        if self._acceleration_noise > 0.0:
            # the drift's acceleration is random, the drift decays with a time constant of 0.5 s
            self._drift += self._acceleration_noise * self._step_dt * torch.randn_like(speed)
            self._drift *= 1.0 - self._step_dt / 0.5
            speed = speed + self._drift
        delta = speed * self._step_dt
        limits = self._asset.data.soft_joint_pos_limits.torch[:, self._joint_ids]
        self._target.add_(delta)
        self._target.clamp_(min=limits[..., 0], max=limits[..., 1])
        self._processed_actions[:] = self._target
        # the lag: the actuators get the target through a first order low pass
        alpha = 1.0 - torch.exp(-self._step_dt / self._tau.clamp(min=1e-4))
        alpha = torch.where(self._tau > 1e-3, alpha, torch.ones_like(alpha))
        self._applied += (self._target - self._applied) * alpha

    def apply_actions(self):
        # called every physics step, only reads the (lagged) target
        self._asset.set_joint_position_target_index(
            target=self._applied, joint_ids=self._joint_ids
        )
        if len(self._hold_ids) > 0:
            self._asset.set_joint_position_target_index(
                target=self._hold_target, joint_ids=self._hold_ids
            )

    def _sample_lag(self, env_ids):
        low, high = self._lag_range
        n = self._tau[env_ids].shape[0]
        self._tau[env_ids] = low + (high - low) * torch.rand(n, 1, device=self._tau.device)

    def reset(self, env_ids: Sequence[int] | None = None) -> None:
        super().reset(env_ids)
        env_ids = slice(None) if env_ids is None else env_ids
        # start from where the joints actually are after the reset event
        self._target[env_ids] = self._asset.data.joint_pos.torch[:, self._joint_ids][env_ids]
        self._processed_actions[env_ids] = self._target[env_ids]
        self._applied[env_ids] = self._target[env_ids]
        self._drift[env_ids] = 0.0
        self._sample_lag(env_ids)


@configclass
class IntegratedJointPositionActionCfg(JointActionCfg):
    """Configuration for :class:`IntegratedJointPositionAction`."""

    class_type: type = IntegratedJointPositionAction

    max_velocity: float = 1.0
    """Joint speed in rad/s (or m/s) reached by an action of 1.0."""

    lag_range: tuple[float, float] = (0.0, 0.0)
    """Time constant in s of the lag between the target and what the actuators get, drawn per
    environment at every reset. (0, 0) means no extra lag."""

    velocity_noise: float = 0.0
    """Random speed (rad/s, standard deviation) added to every joint at every step."""

    acceleration_noise: float = 0.0
    """Random acceleration (rad/s^2, standard deviation) that makes the joint speed drift."""

    hold_joints: list[str] = []
    """Joints held at hold_positions all the time (not controlled by the policy)."""

    hold_positions: list[float] = []
