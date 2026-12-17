"""The place target orientation (no ROS needed): pytest test/"""

import json
from pathlib import Path

import numpy as np
from omniman_rl_inference.handover import tool_quaternion

MODELS = Path(__file__).resolve().parents[1] / "models"


def test_tool_quaternion_matches_the_place_model():
    # the exporter stored the orientation of the second target (y < 0) in the model
    spec = json.loads(str(np.load(MODELS / "place_policy_v2.npz")["spec"]))
    term = next(t for t in spec["observations"] if t["type"] == "pose_command")
    assert np.allclose(tool_quaternion(0.34, -0.15), term["quat"], atol=1e-6)


def test_tool_quaternion_is_a_unit_quaternion_turned_towards_the_target():
    for x, y in ((0.383, 0.197), (0.34, -0.15), (0.3, 0.0)):
        q = np.array(tool_quaternion(x, y))
        assert np.isclose(np.linalg.norm(q), 1.0)
    # straight ahead: only the flat reference, no turn
    assert np.allclose(tool_quaternion(0.3, 0.0), [0.0, 0.7071068, 0.0, 0.7071068], atol=1e-6)
    # the other side turns the other way
    left, right = tool_quaternion(0.383, 0.197), tool_quaternion(0.383, -0.197)
    assert np.isclose(left[0], -right[0]) and np.isclose(left[2], -right[2])
