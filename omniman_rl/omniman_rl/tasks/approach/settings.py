"""The numbers of the approach simulation, read from one YAML file.

Edit omniman_rl_inference/config/approach_settings.yaml (or point the environment variable
APPROACH_SETTINGS at another file), then start the training again. approach_env_cfg.py reads the
names below, nothing else needs to change.
"""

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
VIEWER_NUM_ENVS = int(_V["num_envs"])
CAMERA_ENV = int(_V["camera_env"])
CAMERA_EYE = _pair(_V["camera_eye"])
CAMERA_LOOKAT = _pair(_V["camera_lookat"])
CAMERA_FOCAL_LENGTH = float(_V["focal_length"])

HOME_EE_POSE = _pair(_S["robot"]["home_ee_pose"])

# pick task
_P = dict(_S["pick"])
# PICK_VARIANT=4cm replaces some of the values with those of the section pick_4cm
_VARIANT = os.environ.get("PICK_VARIANT", "")
if _VARIANT:
    _P.update(_S[f"pick_{_VARIANT}"])
PICK_CUBE_SIZE = float(_P["cube_size"])
# taller than wide: the cube on a plate
PICK_CUBE_HEIGHT = float(_P.get("cube_height", _P["cube_size"]))
PICK_GRIPPER_GRIP = _pair(_P["gripper_grip_sim"])
PICK_CUBE_YAW = float(_P["cube_yaw"])
PICK_SEEN_POSITION_NOISE = float(_P["seen_position_noise"])
PICK_SEEN_YAW_NOISE = float(_P["seen_yaw_noise"])
PICK_HELD_DISTANCE = float(_P["held_distance"])
PICK_HELD_BAND = _pair(_P["held_finger_band"])
PICK_HOLD_STEPS = int(round(float(_P["hold_time"]) * 30))  # 30 control steps per second
PICK_GRASP_HEIGHT = float(_P["grasp_height"])
PICK_CLOSE_DISTANCE = float(_P["close_distance"])
PICK_EMPTY_FINGER = float(_P["empty_finger"])
PICK_GRIPPER_STILL_DISTANCE = float(_P["gripper_still_distance"])
PICK_EPISODE_LENGTH = float(_P["episode_length"])
PICK_MAX_JOINT_SPEED = float(_P.get("max_joint_speed", MAX_JOINT_SPEED))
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

# start the pick penalties (cube pushed, table touched) at this share and raise them in training;
# 1.0 means full from the start. Set with the environment variable PICK_PENALTY_START.
PICK_PENALTY_START = float(os.environ.get("PICK_PENALTY_START", "1.0"))
# PICK_RESUME=1 when training continues from a checkpoint: the jitter penalties (joint_acc,
# action_rate,
# joint_vel) start at their final weights instead of rising again from the weak start values
PICK_RESUME = os.environ.get("PICK_RESUME", "") == "1"
