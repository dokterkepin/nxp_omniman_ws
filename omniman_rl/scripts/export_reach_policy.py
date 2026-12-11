"""Export a trained reach checkpoint to a numpy file for the real robot.

Run it inside the Isaac Lab environment (needs torch and omniman_rl):

    cd ~/IsaacLab
    uv run --extra importers python -I \
        ~/workspaces/nxp_omniman_ws/src/omniman_rl/scripts/export_reach_policy.py \
        ~/IsaacLab/logs/rsl_rl/reach_omniarm/<run>/model_999.pt

The output goes to omniman_rl_inference/models/reach_policy.npz and also holds the joint
names, home pose, joint limits, target range and control rate the policy was trained with,
read from the task config and the URDF, so the robot side cannot drift from training.
"""

import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import torch

from omniman_rl.assets import OMNIARM_ARM_JOINTS, OMNIARM_CFG
from omniman_rl.assets.omniarm import _URDF_PATH
from omniman_rl.tasks.reach.reach_env_cfg import OmniarmReachEnvCfg

CONTROL_DT = 4 / 120  # decimation 4 at 120 Hz physics, see ReachEnvCfg


def main(checkpoint: str, out: str):
    ck = torch.load(checkpoint, map_location="cpu", weights_only=False)
    sd = ck["actor_state_dict"]
    assert not any(
        "obs_normalizer" in k and "mean" in k for k in sd
    ), "observation normalization is not supported"
    arrays = {}
    for i, layer in enumerate((0, 2, 4)):
        arrays[f"w{i}"] = sd[f"mlp.{layer}.weight"].numpy()
        arrays[f"b{i}"] = sd[f"mlp.{layer}.bias"].numpy()
    assert arrays["w0"].shape[1] == 25, "unexpected observation size"

    cfg = OmniarmReachEnvCfg()
    ranges = cfg.commands.ee_pose.ranges
    joints = {j.get("name"): j for j in ET.parse(_URDF_PATH).getroot().findall("joint")}
    lower = [float(joints[n].find("limit").get("lower")) for n in OMNIARM_ARM_JOINTS]
    upper = [float(joints[n].find("limit").get("upper")) for n in OMNIARM_ARM_JOINTS]

    np.savez(
        out,
        **arrays,
        joint_names=np.array(OMNIARM_ARM_JOINTS),
        default_q=np.array([OMNIARM_CFG.init_state.joint_pos[n] for n in OMNIARM_ARM_JOINTS]),
        lower=np.array(lower),
        upper=np.array(upper),
        target_min=np.array([ranges.pos_x[0], ranges.pos_y[0], ranges.pos_z[0]]),
        target_max=np.array([ranges.pos_x[1], ranges.pos_y[1], ranges.pos_z[1]]),
        max_velocity=np.array(cfg.actions.arm_action.max_velocity),
        control_dt=np.array(CONTROL_DT),
    )
    print(f"saved {out}")


if __name__ == "__main__":
    default_out = (
        Path(__file__).resolve().parents[2]
        / "omniman_rl_inference"
        / "models"
        / "reach_policy.npz"
    )
    main(sys.argv[1], sys.argv[2] if len(sys.argv) > 2 else str(default_out))
