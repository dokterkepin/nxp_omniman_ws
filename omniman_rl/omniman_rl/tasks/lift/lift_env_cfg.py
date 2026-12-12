"""Lift task for the Omniman arm: grasp a cube from the table and carry it to a goal point.

Matches the real setup: a 5 cm cube on a 25 x 23 cm table whose top is about 21.5 cm above the
bottom of the mobile base (randomized +-2 cm), right in front of the robot. The arm starts above
the table with the gripper open. The cube is placed at a random spot and yaw, and a random goal
point is given 3 to 9 cm above the table. The goal moves once in the middle of the episode, so
the policy also learns to carry a held cube from one point to another (lift, then carry to a
place spot). The policy controls the 6 arm joints (speed limited to 1 rad/s) and an open/close
gripper command. Releasing the cube is left to the robot side: it opens the gripper once the
cube is at the goal.

The 5 cm cube only just fits in the 5.8 cm gripper, so the policy sees the cube yaw (from the
ArUco marker on the real robot) and is rewarded for turning the gripper to match it.

Domain randomization: cube mass and friction, finger friction, arm motor gains, arm lag, table
height and tilt, start pose, and noise on every observation.

All positions are in the base_link frame. base_link is 0.09 m above the floor.
"""

import isaaclab.envs.mdp as mdp
import isaaclab.sim as sim_utils
from isaaclab.actuators import ImplicitActuatorCfg
from isaaclab.assets import ArticulationCfg, AssetBaseCfg, RigidObjectCfg
from isaaclab.envs import ManagerBasedRLEnvCfg
from isaaclab.managers import CurriculumTermCfg as CurrTerm
from isaaclab.managers import EventTermCfg as EventTerm
from isaaclab.managers import ObservationGroupCfg as ObsGroup
from isaaclab.managers import ObservationTermCfg as ObsTerm
from isaaclab.managers import RewardTermCfg as RewTerm
from isaaclab.managers import SceneEntityCfg
from isaaclab.managers import TerminationTermCfg as DoneTerm
from isaaclab.scene import InteractiveSceneCfg
from isaaclab.utils import configclass, replace
from isaaclab.utils.noise import UniformNoiseCfg as Unoise
from isaaclab.visualizers import TrackingCameraCfg, VisualizerCfg

from isaaclab_newton.physics import (
    MJWarpSolverCfg,
    NewtonCfg,
    NewtonCollisionPipelineCfg,
    NewtonShapeCfg,
)

from isaaclab_tasks.utils import PresetCfg

from omniman_rl import mdp as omni_mdp
from omniman_rl.assets import OMNIARM_ARM_JOINTS, OMNIARM_CFG, OMNIARM_FINGER_JOINTS

FLOOR_Z = -0.09
BASE_BOTTOM_Z = -0.0775  # bottom of the mobile base body (Base_link mesh), not the wheels
BASE_FRONT_X = 0.127  # front edge of the mobile base
TABLE_TOP_Z = BASE_BOTTOM_Z + 0.215  # measured on the real table: 21.5 cm above the base bottom
TABLE_HEIGHT_RANDOM = 0.02  # table top height varies by +-2 cm between episodes
TABLE_GAP = 0.01  # table front edge 1 cm in front of the base
# The real table is 23 x 25 cm. The simulated one is larger so the cube can start anywhere the
# arm can grasp it: the table can then be moved further from the robot. The arm reaches the
# cube position with the grasp point out to x = 0.44 m (see CUBE_X below).
TABLE_SIZE_X = 0.37  # length, away from the robot (x 0.137 to 0.507)
TABLE_SIZE_Y = 0.40  # width, side to side
CUBE_SIZE = 0.05  # gripper opens to about 0.058 m between the fingers
CUBE_REST_Z = TABLE_TOP_Z + CUBE_SIZE / 2
# Cube start area on the table (base_link frame). Checked with the arm forward kinematics at
# the cube height: the grasp point reaches all of it within 1 cm, but the gripper has to tilt
# further the further away the cube is (about 15 deg at x 0.25, 45 deg at 0.42, 55 deg at 0.44).
CUBE_X = (0.17, 0.44)
CUBE_Y = (-0.12, 0.12)
LIFTED_ABOVE_TABLE = CUBE_SIZE / 2 + 0.025  # cube counts as lifted 2.5 cm above its rest height
GRASP_OFFSET = 0.02  # finger pads are centred 2 cm beyond ee_link along its z axis

# gripper about 10 cm above the cube, tilted ~55 deg down, fingers open. Solved with the arm
# forward kinematics: the table top is level with the shoulder, so the arm cannot point straight
# down this high, and with the +-0.15 rad start noise the fingers never start in the cube.
LIFT_HOME_JOINT_POS = {
    "shoulder_yaw_joint": 0.0,
    "upper_shoulder_pitch_joint": 0.20,
    "arm_yaw_joint": 0.0,
    "forearm_pitch_joint": -0.90,
    "wrist_pitch_joint": 1.50,
    "palm_yaw_joint": 0.0,
    "left_finger_prismatic_joint": 0.019,
    "right_finger_prismatic_joint": -0.019,
}

# finger targets: positive left / negative right moves the fingers apart
GRIPPER_OPEN = {"left_finger_prismatic_joint": 0.019, "right_finger_prismatic_joint": -0.019}
GRIPPER_CLOSED = {"left_finger_prismatic_joint": -0.010, "right_finger_prismatic_joint": 0.010}


##
# Physics
##


@configclass
class LiftPhysicsCfg(PresetCfg):
    """Isaac Lab's lift task settings, with an elliptic friction cone and a high impratio.

    MuJoCo's default (pyramidal cone, impratio 1) lets a grasped object slip out of the fingers.
    """

    newton_mjwarp = NewtonCfg(
        solver_cfg=MJWarpSolverCfg(
            solver="newton",
            integrator="implicitfast",
            njmax=300,
            nconmax=200,
            impratio=10.0,
            cone="elliptic",
            iterations=100,
            ls_iterations=50,
            use_mujoco_contacts=False,
            ccd_iterations=35,
        ),
        collision_cfg=NewtonCollisionPipelineCfg(rigid_contact_max=1_000_000),
        default_shape_cfg=NewtonShapeCfg(),
        num_substeps=2,
        debug_mode=False,
    )
    default = newton_mjwarp


##
# Scene
##


@configclass
class LiftSceneCfg(InteractiveSceneCfg):
    robot: ArticulationCfg = replace(
        OMNIARM_CFG,
        prim_path="{ENV_REGEX_NS}/Robot",
        init_state=ArticulationCfg.InitialStateCfg(joint_pos=LIFT_HOME_JOINT_POS),
        actuators={
            **OMNIARM_CFG.actuators,
            # stiffer finger drive than reach, so the grip (10 N per finger) holds the cube.
            # Real grip force of the Dynamixel gripper is not measured yet.
            "gripper_hold": ImplicitActuatorCfg(
                joint_names_expr=OMNIARM_FINGER_JOINTS,
                joint_effort_limit=10.0,
                stiffness=1000.0,
                damping=20.0,
            ),
        },
    )

    # the real table, right in front of the mobile base. A kinematic body (it never falls or
    # gets pushed) so its height and tilt can be randomized at every reset.
    table = RigidObjectCfg(
        prim_path="{ENV_REGEX_NS}/Table",
        init_state=RigidObjectCfg.InitialStateCfg(
            pos=(BASE_FRONT_X + TABLE_GAP + TABLE_SIZE_X / 2, 0.0, (TABLE_TOP_Z + FLOOR_Z) / 2)
        ),
        spawn=sim_utils.CuboidCfg(
            size=(TABLE_SIZE_X, TABLE_SIZE_Y, TABLE_TOP_Z - FLOOR_Z),
            rigid_props=sim_utils.UsdPhysicsRigidBodyCfg(kinematic_enabled=True),
            mass_props=sim_utils.MassCfg(mass=50.0),
            collision_props=sim_utils.UsdPhysicsCollisionCfg(),
            visual_material=sim_utils.PreviewSurfaceCfg(diffuse_color=(0.35, 0.25, 0.2)),
        ),
    )

    object = RigidObjectCfg(
        prim_path="{ENV_REGEX_NS}/Object",
        init_state=RigidObjectCfg.InitialStateCfg(
            pos=((CUBE_X[0] + CUBE_X[1]) / 2, 0.0, CUBE_REST_Z)
        ),
        spawn=sim_utils.CuboidCfg(
            size=(CUBE_SIZE, CUBE_SIZE, CUBE_SIZE),
            rigid_props=sim_utils.UsdPhysicsRigidBodyCfg(),
            collision_props=sim_utils.UsdPhysicsCollisionCfg(),
            mass_props=sim_utils.MassCfg(mass=0.08),
            physics_material=sim_utils.RigidBodyMaterialCfg(
                static_friction=1.0, dynamic_friction=1.0
            ),
            visual_material=sim_utils.PreviewSurfaceCfg(diffuse_color=(0.1, 0.5, 0.9)),
        ),
    )

    ground = AssetBaseCfg(
        prim_path="/World/ground",
        init_state=AssetBaseCfg.InitialStateCfg(pos=(0.0, 0.0, FLOOR_Z)),
        spawn=sim_utils.GroundPlaneCfg(),
    )

    light = AssetBaseCfg(
        prim_path="/World/light",
        spawn=sim_utils.DomeLightCfg(color=(0.75, 0.75, 0.75), intensity=2500.0),
    )


##
# MDP
##


@configclass
class CommandsCfg:
    # goal point for the cube, in the base_link frame, 3-9 cm above the table
    # (higher forces a strong tilt, the table top is level with the shoulder)
    object_pose = mdp.UniformPoseCommandCfg(
        asset_name="robot",
        body_name="ee_link",
        resampling_time_range=(4.0, 6.0),  # about two goals per 10 s episode
        debug_vis=True,
        ranges=mdp.UniformPoseCommandCfg.Ranges(
            pos_x=(0.17, 0.42),
            pos_y=(-0.12, 0.12),
            pos_z=(CUBE_REST_Z + 0.03, CUBE_REST_Z + 0.09),
            roll=(0.0, 0.0),
            pitch=(0.0, 0.0),
            yaw=(0.0, 0.0),
        ),
    )


@configclass
class ActionsCfg:
    arm_action = omni_mdp.IntegratedJointPositionActionCfg(
        asset_name="robot",
        joint_names=OMNIARM_ARM_JOINTS,
        max_velocity=1.0,
        # the real arm follows its command 0.11 to 0.18 s late (measured on the robot)
        lag_range=(0.03, 0.22),
    )
    gripper_action = mdp.BinaryJointPositionActionCfg(
        asset_name="robot",
        joint_names=OMNIARM_FINGER_JOINTS,
        open_command_expr=GRIPPER_OPEN,
        close_command_expr=GRIPPER_CLOSED,
    )


@configclass
class ObservationsCfg:
    @configclass
    class PolicyCfg(ObsGroup):
        joint_pos = ObsTerm(func=mdp.joint_pos_rel, noise=Unoise(n_min=-0.01, n_max=0.01))
        joint_vel = ObsTerm(func=mdp.joint_vel_rel, noise=Unoise(n_min=-0.05, n_max=0.05))
        # ArUco noise on the real robot: a few millimetres and a few degrees
        object_position = ObsTerm(
            func=omni_mdp.object_position_in_robot_root_frame,
            noise=Unoise(n_min=-0.008, n_max=0.008),
        )
        object_yaw = ObsTerm(
            func=omni_mdp.object_yaw_mod90_in_robot_root_frame,
            noise=Unoise(n_min=-0.05, n_max=0.05),
        )
        target_object_position = ObsTerm(
            func=mdp.generated_commands, params={"command_name": "object_pose"}
        )
        actions = ObsTerm(func=omni_mdp.last_action_clipped)

        def __post_init__(self):
            self.enable_corruption = True
            self.concatenate_terms = True

    policy: PolicyCfg = PolicyCfg()


@configclass
class EventCfg:
    reset_all = EventTerm(func=mdp.reset_scene_to_default, mode="reset")

    # table height +-1 cm (measurement error, uneven floor) and a slight tilt
    reset_table = EventTerm(
        func=mdp.reset_root_state_uniform,
        mode="reset",
        params={
            "pose_range": {
                "z": (-TABLE_HEIGHT_RANDOM, TABLE_HEIGHT_RANDOM),
                "roll": (-0.02, 0.02),
                "pitch": (-0.02, 0.02),
            },
            "velocity_range": {},
            "asset_cfg": SceneEntityCfg("table"),
        },
    )

    reset_arm = EventTerm(
        func=mdp.reset_joints_by_offset,
        mode="reset",
        params={
            "asset_cfg": SceneEntityCfg("robot", joint_names=OMNIARM_ARM_JOINTS),
            "position_range": (-0.15, 0.15),
            "velocity_range": (0.0, 0.0),
        },
    )

    reset_object_position = EventTerm(
        func=mdp.reset_root_state_uniform,
        mode="reset",
        params={
            "pose_range": {
                "x": (-(CUBE_X[1] - CUBE_X[0]) / 2, (CUBE_X[1] - CUBE_X[0]) / 2),
                "y": (CUBE_Y[0], CUBE_Y[1]),
                # dropped from just above the highest possible table top
                "z": (TABLE_HEIGHT_RANDOM + 0.003, TABLE_HEIGHT_RANDOM + 0.003),
                "yaw": (-0.785, 0.785),  # every yaw, the cube repeats every 90 degrees
            },
            "velocity_range": {},
            "asset_cfg": SceneEntityCfg("object"),
        },
    )

    # domain randomization, sampled once per environment at startup
    cube_friction = EventTerm(
        func=mdp.randomize_rigid_body_material,
        mode="startup",
        params={
            "asset_cfg": SceneEntityCfg("object"),
            "static_friction_range": (0.4, 1.0),
            "dynamic_friction_range": (0.4, 1.0),
            "restitution_range": (0.0, 0.0),
            "num_buckets": 64,
        },
    )

    finger_friction = EventTerm(
        func=mdp.randomize_rigid_body_material,
        mode="startup",
        params={
            "asset_cfg": SceneEntityCfg(
                "robot", body_names=["left_finger_link", "right_finger_link"]
            ),
            "static_friction_range": (0.6, 1.2),
            "dynamic_friction_range": (0.6, 1.2),
            "restitution_range": (0.0, 0.0),
            "num_buckets": 64,
        },
    )

    cube_mass = EventTerm(
        func=mdp.randomize_rigid_body_mass,
        mode="startup",
        params={
            "asset_cfg": SceneEntityCfg("object"),
            "mass_distribution_params": (0.03, 0.15),
            "operation": "abs",
        },
    )

    arm_gains = EventTerm(
        func=mdp.randomize_actuator_gains,
        mode="startup",
        params={
            "asset_cfg": SceneEntityCfg("robot", joint_names=OMNIARM_ARM_JOINTS),
            "stiffness_distribution_params": (0.8, 1.2),
            "damping_distribution_params": (0.8, 1.2),
            "operation": "scale",
        },
    )


@configclass
class RewardsCfg:
    reaching_object = RewTerm(
        func=omni_mdp.object_ee_distance, params={"std": 0.1, "offset": GRASP_OFFSET}, weight=1.0
    )

    # turn the gripper so the fingers close across two faces of the cube
    gripper_alignment = RewTerm(
        func=omni_mdp.gripper_object_yaw_alignment,
        params={"std": 0.08, "offset": GRASP_OFFSET},
        weight=2.0,
    )

    lifting_object = RewTerm(
        func=omni_mdp.object_is_lifted, params={"above_table": LIFTED_ABOVE_TABLE}, weight=15.0
    )

    object_goal_tracking = RewTerm(
        func=omni_mdp.object_goal_distance,
        params={"std": 0.3, "above_table": LIFTED_ABOVE_TABLE, "command_name": "object_pose"},
        weight=16.0,
    )

    object_goal_tracking_fine = RewTerm(
        func=omni_mdp.object_goal_distance,
        params={"std": 0.05, "above_table": LIFTED_ABOVE_TABLE, "command_name": "object_pose"},
        weight=10.0,
    )

    # the last centimetres: the cube has to be placed on a spot, not just near it
    object_goal_tracking_precise = RewTerm(
        func=omni_mdp.object_goal_distance,
        params={"std": 0.015, "above_table": LIFTED_ABOVE_TABLE, "command_name": "object_pose"},
        weight=10.0,
    )

    action_rate = RewTerm(func=mdp.action_rate_l2, weight=-1e-4)
    # keeps the raw actions near [-1, 1], only that part is used
    action_limit = RewTerm(func=omni_mdp.action_out_of_range, weight=-1e-2)
    joint_vel = RewTerm(
        func=mdp.joint_vel_l2,
        weight=-1e-4,
        params={"asset_cfg": SceneEntityCfg("robot", joint_names=OMNIARM_ARM_JOINTS)},
    )


@configclass
class TerminationsCfg:
    time_out = DoneTerm(func=mdp.time_out, time_out=True)

    # cube fell off the table
    object_dropping = DoneTerm(
        func=mdp.root_height_below_minimum,
        params={"minimum_height": TABLE_TOP_Z - 0.05, "asset_cfg": SceneEntityCfg("object")},
    )


@configclass
class CurriculumCfg:
    action_rate = CurrTerm(
        func=mdp.modify_reward_weight,
        params={"term_name": "action_rate", "weight": -1e-1, "num_steps": 10000},
    )
    joint_vel = CurrTerm(
        func=mdp.modify_reward_weight,
        params={"term_name": "joint_vel", "weight": -1e-1, "num_steps": 10000},
    )


##
# Environment
##


@configclass
class OmniarmLiftEnvCfg(ManagerBasedRLEnvCfg):
    scene: LiftSceneCfg = LiftSceneCfg(num_envs=4096, env_spacing=2.0)
    observations: ObservationsCfg = ObservationsCfg()
    actions: ActionsCfg = ActionsCfg()
    commands: CommandsCfg = CommandsCfg()
    rewards: RewardsCfg = RewardsCfg()
    terminations: TerminationsCfg = TerminationsCfg()
    events: EventCfg = EventCfg()
    curriculum: CurriculumCfg = CurriculumCfg()

    def __post_init__(self):
        self.decimation = 4  # 30 Hz control, same as reach
        self.episode_length_s = 10.0
        self.sim.dt = 1 / 120
        self.sim.render_interval = self.decimation
        self.sim.physics = LiftPhysicsCfg()
        self.sim.visualizer_cfgs = VisualizerCfg(
            eye=(1.2, -1.2, 0.8),
            lookat=(0.25, 0.0, 0.05),
            cameras=[
                TrackingCameraCfg(
                    eye=(0.9, -0.9, 0.6), lookat=(0.25, 0.0, 0.05), focal_length=28.0
                )
            ],
        )
