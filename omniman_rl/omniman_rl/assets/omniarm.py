"""Articulation config for the Omniman arm (6 DOF + locked gripper) on a fixed base.

The URDF is read straight from the omniman_description ROS package. The mobile base
is a rigid body without joints, so it only acts as the table the arm is mounted on.
"""

from pathlib import Path

import isaaclab.sim as sim_utils
from isaaclab.actuators import ImplicitActuatorCfg
from isaaclab.assets import ArticulationCfg

# omniman_rl/omniman_rl/assets/omniarm.py -> parents[3] is the workspace src folder
_WS_SRC = Path(__file__).resolve().parents[3]
_DESCRIPTION_DIR = _WS_SRC / "omniman_description"
_URDF_PATH = _DESCRIPTION_DIR / "urdf" / "omniarm.urdf"
_USD_CACHE_DIR = _WS_SRC / "omniman_rl" / "usd_cache"

OMNIARM_ARM_JOINTS = [
    "shoulder_yaw_joint",
    "upper_shoulder_pitch_joint",
    "arm_yaw_joint",
    "forearm_pitch_joint",
    "wrist_pitch_joint",
    "palm_yaw_joint",
]

OMNIARM_FINGER_JOINTS = ["left_finger_prismatic_joint", "right_finger_prismatic_joint"]

OMNIARM_CFG = ArticulationCfg(
    spawn=sim_utils.UrdfFileCfg(
        asset_path=str(_URDF_PATH),
        usd_dir=str(_USD_CACHE_DIR),
        # the URDF uses package:// mesh paths, tell the importer where the package is
        ros_package_paths=[{"name": "omniman_description", "path": str(_DESCRIPTION_DIR)}],
        fix_base=True,
        # keep fixed links (ee_link is used as the reach frame)
        merge_fixed_joints=False,
        self_collision=False,
        activate_contact_sensors=False,
    ),
    init_state=ArticulationCfg.InitialStateCfg(
        joint_pos={
            "shoulder_yaw_joint": 0.0,
            "upper_shoulder_pitch_joint": -0.6,
            "arm_yaw_joint": 0.0,
            "forearm_pitch_joint": -1.0,
            "wrist_pitch_joint": 0.0,
            "palm_yaw_joint": 0.0,
            "left_finger_prismatic_joint": 0.0,
            "right_finger_prismatic_joint": 0.0,
        },
    ),
    actuators={
        # Robstride motors, gains from effort_kp / effort_kd in nxp_omniman.urdf.xacro
        "arm_robstride": ImplicitActuatorCfg(
            joint_names_expr=[
                "shoulder_yaw_joint",
                "upper_shoulder_pitch_joint",
                "arm_yaw_joint",
                "forearm_pitch_joint",
            ],
            joint_effort_limit=10.0,
            stiffness=500.0,
            damping=5.0,
            # reflected rotor inertia of the geared motor, also keeps the simulation stable
            armature=0.01,
        ),
        # Dynamixel XM430-W350 (about 4.1 N.m stall at 12 V). Stiffness is estimated from
        # the default Position P Gain 800, damping is added only for simulation stability.
        "wrist_dynamixel": ImplicitActuatorCfg(
            joint_names_expr=["wrist_pitch_joint", "palm_yaw_joint"],
            joint_effort_limit=4.0,
            stiffness=19.0,
            damping=1.0,
            armature=0.002,
        ),
        # Gripper fingers. Reach holds them at 0, the lift task opens and closes them.
        # The mimic tag in the URDF is not relied on, each finger has its own drive.
        "gripper_hold": ImplicitActuatorCfg(
            joint_names_expr=["left_finger_prismatic_joint", "right_finger_prismatic_joint"],
            joint_effort_limit=10.0,
            stiffness=200.0,
            damping=10.0,
        ),
    },
)
