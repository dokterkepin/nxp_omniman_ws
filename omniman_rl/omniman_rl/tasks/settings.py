"""The numbers of the pick and place simulations, read from one YAML file.

Edit omniman_rl_inference/config/task_settings.yaml (or point the environment variable
TASK_SETTINGS at another file), then start the training again. The env configs of the tasks read
the names below, nothing else needs to change.
"""

import math
import os
from pathlib import Path

import yaml

DEFAULT_FILE = (
    Path(__file__).resolve().parents[3]
    / "omniman_rl_inference"
    / "config"
    / "task_settings.yaml"
)
SETTINGS_FILE = Path(os.environ.get("TASK_SETTINGS", DEFAULT_FILE))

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

# episode
EPISODE_LENGTH = float(_S["episode"]["length"])
ENV_SPACING = float(_S["episode"]["env_spacing"])

# viewer
_V = _S["viewer"]
RENDER_EVERY = int(_V["render_every"])
# the robots stand in a grid (91 per row for 8192 robots), so what the window draws and where the
# camera looks depend on the number of robots of the run: the viewer command and the training
# script set VIEWER_NUM_ENVS to their --num_envs, without it the task default (4096) is used
VIEWER_NUM_ENVS = int(os.environ.get("VIEWER_NUM_ENVS", 4096))
_COLUMNS = math.ceil(math.sqrt(VIEWER_NUM_ENVS))  # robots per row of the grid
_ROWS = math.ceil(VIEWER_NUM_ENVS / _COLUMNS)
_BLOCK = min(int(_V["block"]), _COLUMNS, _ROWS)  # a square of this many robots per side
VISIBLE_ENVS = [r * _COLUMNS + c for r in range(_BLOCK) for c in range(_BLOCK)]
# robot 0 stands at the front corner (x +, y -); a row goes towards y +, the next row towards x -
_MIDDLE = (
    -(_BLOCK - 1) / 2 * ENV_SPACING,
    (_BLOCK - 1) / 2 * ENV_SPACING,
    float(_V["look_height"]),
)
CAMERA_ENV = 0
CAMERA_EYE = tuple(m + d for m, d in zip(_MIDDLE, _pair(_V["camera_from_middle"])))
CAMERA_LOOKAT = tuple(m + d for m, d in zip(_MIDDLE, _pair(_V["look_shift"]) + (0.0,)))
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
PICK_SUCCESS_LIFT = float(_P["success_lift"])
PICK_HOVER_GRACE = int(_P["hover_grace_steps"])
PICK_HOVER_RAMP = int(_P["hover_ramp_steps"])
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
PICK_PENALTY_RAMP = int(_PR.pop("penalty_ramp_steps"))
# these weights start at the *_start value and rise in a straight line to the final one
PICK_START = {k[: -len("_start")]: float(_PR.pop(k)) for k in list(_PR) if k.endswith("_start")}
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
