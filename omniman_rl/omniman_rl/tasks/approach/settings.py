"""The numbers of the approach simulation, read from one YAML file.

Edit omniman_rl_inference/config/approach_settings.yaml (or point the environment variable
APPROACH_SETTINGS at another file), then start the training again. approach_env_cfg.py reads the
names below, nothing else needs to change.
"""

import math
import os
from pathlib import Path

import yaml

DEFAULT_FILE = (
    Path(__file__).resolve().parents[4]
    / "omniman_rl_inference"
    / "config"
    / "approach_settings.yaml"
)
SETTINGS_FILE = Path(os.environ.get("APPROACH_SETTINGS", DEFAULT_FILE))

with open(SETTINGS_FILE) as _f:
    _S = yaml.safe_load(_f)


def _pair(values):
    return tuple(float(v) for v in values)


# robot
HOME_JOINT_POS = {k: float(v) for k, v in _S["robot"]["home_joint_pos"].items()}
GRIPPER_OPEN = _pair(_S["robot"]["gripper_open"])
MAX_JOINT_SPEED = float(_S["robot"]["max_joint_speed"])
ARM_LAG_RANGE = _pair(_S["robot"]["arm_lag_range"])
HOME_RANDOM = float(_S["robot"]["home_random"])

# cube
CUBE_X = _pair(_S["cube"]["x"])
CUBE_Y = _pair(_S["cube"]["y"])
TABLE_HEIGHT_RANDOM = float(_S["cube"]["table_height_random"])

# waypoints
_W = _S["waypoints"]
PITCH_X = _pair(_W["pitch_x"])
PITCH_MIN = _pair(_W["pitch_min"])
PITCH_MAX = _pair(_W["pitch_max"])
PITCH_FRACTION = _pair(_W["pitch_fraction"])
GRASP_HEIGHT_OFFSET = float(_W["grasp_height_offset"])
PREGRASP_DISTANCE = _pair(_W["pregrasp_distance"])
LIFT_HEIGHT = _pair(_W["lift_height"])
PLACE_AHEAD = _pair(_W["place_ahead"])
PLACE_X_RANGE = _pair(_W["place_x_range"])
PLACE_SPREAD = float(_W["place_spread"])
PLACE_Y_LIMIT = float(_W["place_y_limit"])
WAYPOINT_TIME = _pair(_W["waypoint_time"])

# episode
EPISODE_LENGTH = float(_S["episode"]["length"])
ENV_SPACING = float(_S["episode"]["env_spacing"])

# rewards
_R = dict(_S["rewards"])
CUBE_PUSH_TOLERANCE = float(_R.pop("cube_push_tolerance"))
CUBE_PUSH_LIMIT = float(_R.pop("cube_push_limit"))
TABLE_MARGIN = float(_R.pop("table_margin"))
TABLE_DEPTH = float(_R.pop("table_depth"))
REWARDS = {k: float(v) for k, v in _R.items()}

# viewer
_V = _S["viewer"]
VISIBLE_ENVS = [int(i) for i in _V["visible_envs"]]
RENDER_EVERY = int(_V["render_every"])
# the camera follows the number of robots of the run: scripts/view_policy.sh sets this variable
VIEWER_NUM_ENVS = int(os.environ.get("VIEWER_NUM_ENVS", _V["num_envs"]))
CAMERA_ENV = int(_V["camera_env"])
CAMERA_EYE = _pair(_V["camera_eye"])
CAMERA_LOOKAT = _pair(_V["camera_lookat"])
CAMERA_FOCAL_LENGTH = float(_V["focal_length"])

# pick task
_P = dict(_S["pick"])
PICK_CUBE_SIZE = float(_P["cube_size"])
# taller than wide: the cube on a plate
PICK_CUBE_HEIGHT = float(_P["cube_height"])
PICK_GRIPPER_GRIP = _pair(_P["gripper_grip_sim"])
PICK_CUBE_YAW = float(_P["cube_yaw"])
PICK_TABLE_SIZE = _pair(_P["table_size"])  # length away from the robot, width
PICK_CUBE_X = _pair(_P["cube_x"])
PICK_CUBE_Y = _pair(_P["cube_y"])
PICK_SEEN_POSITION_NOISE = float(_P["seen_position_noise"])
PICK_SEEN_YAW_NOISE = float(_P["seen_yaw_noise"])
PICK_HELD_DISTANCE = float(_P["held_distance"])
PICK_HELD_BAND = _pair(_P["held_finger_band"])
PICK_HOLD_STEPS = int(round(float(_P["hold_time"]) * 30))  # 30 control steps per second
PICK_GRASP_HEIGHT = float(_P["grasp_height"])
PICK_CLOSE_DISTANCE = float(_P["close_distance"])
PICK_GRADE_EDGE_SHARE = float(_P["grade_edge_share"])
PICK_EMPTY_FINGER = float(_P["empty_finger"])
PICK_GRIPPER_STILL_DISTANCE = float(_P["gripper_still_distance"])
PICK_EPISODE_LENGTH = float(_P["episode_length"])
PICK_MAX_JOINT_SPEED = float(_P["max_joint_speed"])
PICK_CLOSE_MAX_JOINT_SPEED = float(_P["close_max_joint_speed"])
PICK_ARM_VELOCITY_NOISE = float(_P["arm_velocity_noise"])
PICK_ARM_ACCELERATION_NOISE = float(_P["arm_acceleration_noise"])
PICK_VELOCITY_READING_NOISE = float(_P["velocity_reading_noise"])
_PR = dict(_P["rewards"])
PICK_PUSH_TOLERANCE = float(_PR.pop("cube_push_tolerance"))
PICK_PUSH_LIMIT = float(_PR.pop("cube_push_limit"))
PICK_LIFTED_ABOVE_TABLE = float(_PR.pop("lifted_above_table"))
PICK_JOINT_ACC_FINAL = float(_PR.pop("joint_acc_final"))
PICK_TABLE_MARGIN = float(_PR.pop("table_margin"))
PICK_HELD_TABLE_RAMP = float(_PR.pop("held_table_ramp"))
PICK_TABLE_DEPTH = float(_PR.pop("table_depth"))
PICK_REWARDS = {k: float(v) for k, v in _PR.items()}
# PICK_RESUME=1 when training continues from a checkpoint: the jitter penalties (joint_acc,
# action_rate,
# joint_vel) start at their final weights instead of rising again from the weak start values
PICK_RESUME = os.environ.get("PICK_RESUME", "") == "1"

# place task
_L = _S["place"]
PLACE_TARGETS = tuple(_pair(t) for t in _L["targets"])  # the spots, one per episode
PLACE_TARGET_PITCH = math.radians(float(_L["target_pitch"]))
PLACE_CUBE_IN_GRIPPER = _pair(_L["cube_in_gripper"])
PLACE_GRIPPER_CLOSED = _pair(_L["gripper_closed_sim"])
PLACE_FINGER_HELD = float(_L["finger_held"])
PLACE_LIFT_HEIGHT = float(_L["lift_height"])
PLACE_MOVING_SPEED = float(_L["moving_speed"])
PLACE_DWELL_DISTANCE = float(_L["dwell_distance"])
PLACE_DWELL_GRACE = int(_L["dwell_grace_steps"])
PLACE_DWELL_RAMP = int(_L["dwell_ramp_steps"])
PLACE_RING_INNER = float(_L["ring_inner"])
PLACE_CUBE_FREE_DISTANCE = float(_L["cube_free_distance"])
PLACE_EPISODE_LENGTH = float(_L["episode_length"])
PLACE_REGRESS_MARGIN = float(_L["regress_margin"])
PLACE_STALL_MIN_GAIN = float(_L["stall_min_gain"])
PLACE_STALL_GRACE = int(_L["stall_grace_steps"])
PLACE_STALL_RAMP = int(_L["stall_ramp_steps"])
PLACE_OPENED_FAR_DISTANCE = float(_L["opened_far_distance"])
_LR = dict(_L["rewards"])
PLACE_TABLE_MARGIN = float(_LR.pop("table_margin"))
PLACE_TABLE_DEPTH = float(_LR.pop("table_depth"))
PLACE_CUBE_MARGIN = float(_LR.pop("cube_margin"))
PLACE_CUBE_ON_TABLE = float(_LR.pop("cube_on_table"))
PLACE_OPENED_EARLY_START = float(_LR.pop("opened_early_start"))
PLACE_FLIP_START = float(_LR.pop("gripper_flip_start"))
PLACE_PENALTY_RAMP = int(_LR.pop("penalty_ramp_steps"))
PLACE_ORIENTATION_START = float(_LR.pop("orientation_distance_start"))
PLACE_STALLED_START = float(_LR.pop("stalled_start"))
PLACE_STALLED_RAMP_STEPS = int(_LR.pop("stalled_ramp_steps"))
PLACE_ORIENTATION_RAMP = int(_LR.pop("orientation_ramp_steps"))
PLACE_REWARDS = {k: float(v) for k, v in _LR.items()}
