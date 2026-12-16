"""The pick-to-place switch and the place target orientation (no ROS needed): pytest test/"""

import json
from pathlib import Path

import numpy as np
from omniman_rl_inference.handover import PickFinished, PlaceFinished, tool_quaternion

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


def feed(detector, steps, gripper, arm, start=0.0, dt=0.1):
    now, result = start, False
    for _ in range(steps):
        result = detector.update(gripper, arm, now)
        now += dt
    return result, now


def test_pick_finished_needs_closed_gripper_and_a_still_arm():
    arm = [0.0] * 6
    # open gripper, still arm: not finished, however long
    done, _ = feed(PickFinished(0.0145, 0.01, 1.5), 100, 0.019, arm)
    assert not done
    # closed on the cube and still for 1.5 s: finished
    done, _ = feed(PickFinished(0.0145, 0.01, 1.5), 20, 0.009, arm)
    assert done
    # closed but moving all the time: not finished
    detector, now = PickFinished(0.0145, 0.01, 1.5), 0.0
    for i in range(50):
        assert not detector.update(0.009, [0.05 * i] * 6, now)
        now += 0.1


def test_pick_finished_counts_from_the_last_movement():
    detector = PickFinished(0.0145, 0.01, 1.5)
    done, now = feed(detector, 10, 0.009, [0.0] * 6)  # 1 s still: not yet
    assert not done
    assert not detector.update(0.009, [0.3] * 6, now)  # the arm moves: the count restarts
    done, _ = feed(detector, 20, 0.009, [0.3] * 6, start=now + 0.1)
    assert done


def test_pick_finished_restarts_when_the_gripper_opens():
    detector = PickFinished(0.0145, 0.01, 1.0)
    done, now = feed(detector, 8, 0.009, [0.0] * 6)
    assert not detector.update(0.019, [0.0] * 6, now)  # opened again
    assert not detector.update(0.009, [0.0] * 6, now + 0.1)  # closed: counts from here
    done, _ = feed(detector, 15, 0.009, [0.0] * 6, start=now + 0.2)
    assert done


def test_place_finished_when_the_gripper_has_been_open_a_while():
    detector = PlaceFinished(0.0155, 0.5)
    now = 0.0
    for _ in range(30):  # closed on the cube
        assert not detector.update(0.009, now)
        now += 0.1
    assert not detector.update(0.019, now)  # opens: the delay starts
    assert not detector.update(0.019, now + 0.3)
    assert detector.update(0.019, now + 0.6)
    # a short flicker open does not count
    detector = PlaceFinished(0.0155, 0.5)
    assert not detector.update(0.019, 0.0)
    assert not detector.update(0.009, 0.3)
    assert not detector.update(0.019, 0.4)
    assert not detector.update(0.019, 0.7)
