import numpy as np

from omniman_rl_inference import waypoints as wp


def test_flat_gripper_points_forward():
    q = wp.tool_orientation(0.0, 0.0)
    assert np.allclose(q, [0.0, np.sqrt(0.5), 0.0, np.sqrt(0.5)], atol=1e-9)
    assert np.allclose(wp.tool_axis(0.0, 0.0), [1.0, 0.0, 0.0], atol=1e-9)


def test_pitch_points_the_tool_down():
    axis = wp.tool_axis(np.radians(30.0), 0.0)
    assert np.allclose(axis, [np.cos(np.radians(30.0)), 0.0, -0.5], atol=1e-9)


def test_pregrasp_is_behind_the_grasp_along_the_axis():
    grasp = np.array([0.30, 0.05, 0.215])
    ee, _ = wp.waypoint(grasp, np.radians(40.0), 0.0)
    back, _ = wp.waypoint(grasp, np.radians(40.0), 0.0, back=0.08)
    assert np.isclose(np.linalg.norm(back - ee), 0.08)
    assert np.allclose(back - ee, -0.08 * wp.tool_axis(np.radians(40.0), 0.0), atol=1e-9)
    # the pads sit GRASP_OFFSET along the axis from ee_link
    axis = wp.tool_axis(np.radians(40.0), 0.0)
    assert np.allclose(ee + wp.GRASP_OFFSET * axis, grasp, atol=1e-9)


def test_pregrasp_shrinks_near_the_base():
    assert wp.pregrasp_scale(0.17) == 0.5
    assert wp.pregrasp_scale(0.40) == 1.0
    assert 0.5 < wp.pregrasp_scale(0.23) < 1.0


def test_settings_file_sets_the_pitch_table():
    old = (wp._PITCH_X, wp._PITCH_MIN, wp._PITCH_MAX)
    try:
        s = wp.load_settings("config/approach_settings.yaml")
        assert len(s["home_ee_pose"]) == 7
        # near the base only a steep gripper reaches the cube, further out a flatter one
        assert np.degrees(wp.pitch_for(0.20, 0.0)) >= 45.0
        assert np.degrees(wp.pitch_for(0.38, 0.0)) <= 31.0
    finally:
        wp._PITCH_X, wp._PITCH_MIN, wp._PITCH_MAX = old
