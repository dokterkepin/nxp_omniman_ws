"""The gripper orientation of the place task.

ee_link orientation used here (checked against the arm forward kinematics):
    z axis = tool axis, points away from the arm towards the target:
             (cos p cos yaw, cos p sin yaw, -sin p)
    y axis = finger opening direction, horizontal
"""

import torch

from isaaclab.utils.math import quat_from_euler_xyz, quat_from_matrix, quat_mul


def tool_orientation(pitch: torch.Tensor, yaw: torch.Tensor) -> torch.Tensor:
    """ee_link quaternion (x, y, z, w): tool axis pitched down by `pitch`, turned by yaw."""
    zeros = torch.zeros_like(pitch)
    ref = torch.tensor([[0.0, 0.0, 1.0], [0.0, 1.0, 0.0], [-1.0, 0.0, 0.0]], device=pitch.device)
    q_ref = quat_from_matrix(ref.expand(pitch.shape[0], 3, 3))
    q = quat_mul(quat_from_euler_xyz(zeros, pitch, zeros), q_ref)
    return quat_mul(quat_from_euler_xyz(zeros, zeros, yaw), q)
