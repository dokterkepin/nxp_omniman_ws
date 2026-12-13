"""Checks every exported policy in models/ loads and runs (no ROS needed): pytest test/"""

from pathlib import Path

import numpy as np
import pytest

from omniman_rl_inference.policy import Input, Policy, PolicyRunner

MODELS = sorted((Path(__file__).resolve().parents[1] / "models").glob("*_policy.npz"))


@pytest.mark.parametrize("path", MODELS, ids=[p.stem for p in MODELS])
def test_policy_runs(path):
    policy = Policy(str(path))  # also compares the network with the exported check values
    q = dict(policy.default_q)
    qd = {j: 0.0 for j in policy.joint_names}
    inputs = {}
    for name, info in policy.inputs.items():
        low = np.array(info.get("min", [0.25, 0.0, 0.2]))
        high = np.array(info.get("max", [0.25, 0.0, 0.2]))
        quat = np.array([0.0, 0.7071, 0.0, 0.7071]) if info.get("pose") else None
        inputs[name] = Input((low + high) / 2.0, yaw=0.1, quat=quat)
    runner = PolicyRunner(policy, velocity_scale=0.5)
    runner.reset(q)
    max_step = (
        0.5
        * policy.control_dt
        * max(
            a["max_velocity"] for a in policy.actions if a["type"] == "integrated_joint_position"
        )
    )
    for _ in range(5):
        command = runner.step(q, qd, inputs)
        assert set(command.arm) == set(policy.arm_joints())
        for joint, target in command.arm.items():
            assert abs(target - q[joint]) <= max_step + 1e-9  # speed limit holds
            q[joint] = target
    assert runner.observation(q, qd, inputs).shape == (policy.obs_dim,)
