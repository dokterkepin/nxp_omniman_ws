"""Pick: staying at the cube without grabbing it, and a weight that rises step by step."""

from __future__ import annotations

from collections.abc import Sequence
from typing import TYPE_CHECKING

import torch

from isaaclab.managers import CurriculumTermCfg, ManagerTermBase, RewardTermCfg, SceneEntityCfg

from .rewards import _grasp_distance

if TYPE_CHECKING:
    from isaaclab.envs import ManagerBasedRLEnv


class HoverAtCube(ManagerTermBase):
    """The finger pads are at the grasp point and the cube is not held. Every such step adds to a
    count: the first `grace` steps are free (closing takes a moment), then the cost rises to 1
    over `ramp` more steps. The count is kept when the arm moves away (leaving and coming back
    does not reset it) and resets only when the cube is held, or in a new episode. Use a negative
    weight: waiting at the cube costs more the longer it goes on, so closing is the way out."""

    def __init__(self, cfg: RewardTermCfg, env: ManagerBasedRLEnv):
        super().__init__(cfg, env)
        self._count = torch.zeros(env.num_envs, device=env.device)

    def reset(self, env_ids=None):
        if env_ids is None:
            self._count[:] = 0.0
        else:
            self._count[env_ids] = 0.0

    def __call__(
        self,
        env: ManagerBasedRLEnv,
        command_name: str,
        distance: float,
        grace: int,
        ramp: int,
        height: float,
        offset: float,
        ee_cfg: SceneEntityCfg = SceneEntityCfg("robot", body_names=["ee_link"]),
        object_cfg: SceneEntityCfg = SceneEntityCfg("object"),
    ) -> torch.Tensor:
        at_cube = _grasp_distance(env, height, offset, ee_cfg, object_cfg) < distance
        held = env.command_manager.get_term(command_name).held()
        self._count = torch.where(held, torch.zeros_like(self._count), self._count)
        self._count = self._count + (at_cube & ~held).float()
        return ((self._count - grace) / ramp).clamp(0.0, 1.0)


class ramp_reward_weight(ManagerTermBase):
    """Curriculum: the reward weight goes in a straight line from `start` to `final` over
    `num_steps` environment steps (24 per training iteration), then stays at `final`."""

    def __init__(self, cfg: CurriculumTermCfg, env: ManagerBasedRLEnv):
        super().__init__(cfg, env)
        self._term_cfg = env.reward_manager.get_term_cfg(cfg.params["term_name"])

    def __call__(
        self,
        env: ManagerBasedRLEnv,
        env_ids: Sequence[int],
        term_name: str,
        start: float,
        final: float,
        num_steps: int,
    ) -> float:
        fraction = min(env.common_step_counter / num_steps, 1.0)
        self._term_cfg.weight = start + (final - start) * fraction
        env.reward_manager.set_term_cfg(term_name, self._term_cfg)
        return self._term_cfg.weight
