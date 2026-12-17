"""What the pick task knows about the cube, in one place. No target pose, no waypoints.

  * the true cube position and yaw at the start of the episode (the rewards and the push penalty),
  * what the policy is told: that position and yaw with a small error, fixed for the whole episode
    (the marker is read once before the pick, then the gripper may hide it),
  * whether the cube is held (between the finger pads, fingers stopped on it) and whether it has
    been held for hold_time, and whether it has been held AND lifted for hold_time (the pick is
    done: the pick task ends the episode there).

All positions are in the base_link frame.
"""

from __future__ import annotations

import torch

from isaaclab.managers import CommandTerm, CommandTermCfg
from isaaclab.utils import configclass
from isaaclab.utils.math import subtract_frame_transforms

from .observations import yaw_from_quat_xyzw
from .rewards import grasp_point_w, table_top_height


class CubeReading(CommandTerm):
    cfg: CubeReadingCfg

    def __init__(self, cfg: CubeReadingCfg, env):
        super().__init__(cfg, env)
        self.robot = env.scene[cfg.asset_name]
        self.cube = env.scene[cfg.object_name]
        self.body_idx = self.robot.find_bodies(cfg.body_name)[0][0]
        self.finger_idx = self.robot.find_joints("gripper_prismatic_joint")[0][0]
        n = self.num_envs
        self.cube_start = torch.zeros(n, 3, device=self.device)
        self.cube_yaw = torch.zeros(n, device=self.device)
        self.cube_seen = torch.zeros(n, 3, device=self.device)
        self.yaw_seen = torch.zeros(n, device=self.device)
        self.hold_count = torch.zeros(n, dtype=torch.long, device=self.device)
        self.finished = torch.zeros(n, dtype=torch.bool, device=self.device)
        # control steps in a row held AND lifted: hold_steps of them is a pick
        self.lift_count = torch.zeros(n, dtype=torch.long, device=self.device)
        self.metrics["held_for_hold_time"] = torch.zeros(n, device=self.device)
        self.metrics["picked"] = torch.zeros(n, device=self.device)

    @property
    def command(self) -> torch.Tensor:
        return self.cube_seen

    def reset(self, env_ids=None):
        if env_ids is None or isinstance(env_ids, slice):
            ids = torch.arange(self.num_envs, device=self.device)
        else:
            ids = torch.as_tensor(env_ids, device=self.device)
        cfg = self.cfg
        pos_b, quat_b = subtract_frame_transforms(
            self.robot.data.root_pos_w.torch[ids],
            self.robot.data.root_quat_w.torch[ids],
            self.cube.data.root_pos_w.torch[ids],
            self.cube.data.root_quat_w.torch[ids],
        )
        self.cube_start[ids, :2] = pos_b[:, :2]
        self.cube_start[ids, 2] = table_top_height(self._env)[ids] + cfg.cube_size / 2.0
        self.cube_yaw[ids] = yaw_from_quat_xyzw(quat_b)
        noise = torch.empty(len(ids), 3, device=self.device).uniform_(-1.0, 1.0)
        self.cube_seen[ids] = self.cube_start[ids] + noise * cfg.seen_position_noise
        yaw_noise = torch.empty(len(ids), device=self.device).uniform_(-1.0, 1.0)
        self.yaw_seen[ids] = self.cube_yaw[ids] + yaw_noise * cfg.seen_yaw_noise
        self.hold_count[ids] = 0
        self.lift_count[ids] = 0
        self.finished[ids] = False
        return super().reset(ids)

    def held(self, ids=None) -> torch.Tensor:
        """Is the cube between the finger pads, with the fingers stopped on it?"""
        if ids is None:
            ids = torch.arange(self.num_envs, device=self.device)
        pads = grasp_point_w(self.robot, self.body_idx, self.cfg.grasp_offset)[ids]
        cube = self.cube.data.root_pos_w.torch[ids]
        point = cube.clone()  # the grasp point: grasp_height above the cube centre
        point[:, 2] += self.cfg.grasp_height
        near = torch.norm(point - pads, dim=1) < self.cfg.held_distance
        finger = self.robot.data.joint_pos.torch[ids, self.finger_idx]
        low, high = self.cfg.held_finger_band
        return near & (finger > low) & (finger < high)

    def lifted(self) -> torch.Tensor:
        """Is the cube centre at least success_lift above where it rests on the table?"""
        z = self.cube.data.root_pos_w.torch[:, 2] - self._env.scene.env_origins[:, 2]
        rest = table_top_height(self._env) + self.cfg.cube_size / 2.0
        return z >= rest + self.cfg.success_lift

    def picked(self) -> torch.Tensor:
        """Held and lifted for hold_steps control steps in a row: the pick is done."""
        return self.lift_count >= self.cfg.hold_steps

    def _resample_command(self, env_ids):
        pass

    def _update_command(self):
        held = self.held()
        self.hold_count = torch.where(held, self.hold_count + 1, torch.zeros_like(self.hold_count))
        self.finished |= self.hold_count >= self.cfg.hold_steps
        lifted_held = held & self.lifted()
        self.lift_count = torch.where(lifted_held, self.lift_count + 1, 0)

    def _update_metrics(self):
        self.metrics["held_for_hold_time"] = self.finished.float()
        self.metrics["picked"] = self.picked().float()


@configclass
class CubeReadingCfg(CommandTermCfg):
    class_type: type = CubeReading
    asset_name: str = "robot"
    object_name: str = "object"
    body_name: str = "ee_link"
    cube_size: float = 0.05  # height of the cube or block: its centre is half of it up
    grasp_offset: float = 0.02  # finger pads are centred this far beyond ee_link along its z axis
    held_distance: float = 0.03  # m, the finger pads this close to the grasp point: held
    grasp_height: float = 0.0  # m above the cube centre where the pads should be
    held_finger_band: tuple[float, float] = (0.0135, 0.0172)  # left finger joint, m
    hold_steps: int = 30  # control steps (30 per second)
    success_lift: float = 0.03  # m the cube centre is lifted, held for hold_steps: a pick
    seen_position_noise: float = 0.006  # m, either way
    seen_yaw_noise: float = 0.05  # rad, either way
    resampling_time_range: tuple[float, float] = (1.0e6, 1.0e6)  # nothing to resample
