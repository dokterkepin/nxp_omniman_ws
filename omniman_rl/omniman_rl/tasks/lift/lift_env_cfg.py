"""Lift task for the Omniman arm: grasp a cube from the table and carry it to a goal point.

The arm starts above the table with the gripper open and pointing down. A 3 cm cube is placed
at a random spot on the table, and a random goal point is given above the table. The policy
controls the 6 arm joints (speed limited to 1 rad/s) and an open/close gripper command.
The cube is not released at the goal yet.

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
TABLE_TOP_Z = 0.0  # table top at base_link height
CUBE_SIZE = 0.03  # gripper opens to about 0.058 m between the fingers
CUBE_REST_Z = TABLE_TOP_Z + CUBE_SIZE / 2
LIFTED_Z = CUBE_REST_Z + 0.025  # cube counts as lifted 2.5 cm above its rest height
GRASP_OFFSET = 0.02  # finger pads are centred 2 cm beyond ee_link along its z axis

# gripper above the table pointing down, fingers open (solved with the arm forward kinematics)
LIFT_HOME_JOINT_POS = {
    "shoulder_yaw_joint": 0.0,
    "upper_shoulder_pitch_joint": -0.62,
    "arm_yaw_joint": 0.0,
    "forearm_pitch_joint": -1.48,
    "wrist_pitch_joint": 1.07,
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

    # low table in front of the mobile base (base front edge is at x = 0.127)
    table = AssetBaseCfg(
        prim_path="{ENV_REGEX_NS}/Table",
        init_state=AssetBaseCfg.InitialStateCfg(pos=(0.35, 0.0, (TABLE_TOP_Z + FLOOR_Z) / 2)),
        spawn=sim_utils.CuboidCfg(
            size=(0.40, 0.60, TABLE_TOP_Z - FLOOR_Z),
            collision_props=sim_utils.UsdPhysicsCollisionCfg(),
            visual_material=sim_utils.PreviewSurfaceCfg(diffuse_color=(0.35, 0.25, 0.2)),
        ),
    )

    object = RigidObjectCfg(
        prim_path="{ENV_REGEX_NS}/Object",
        init_state=RigidObjectCfg.InitialStateCfg(pos=(0.25, 0.0, CUBE_REST_Z)),
        spawn=sim_utils.CuboidCfg(
            size=(CUBE_SIZE, CUBE_SIZE, CUBE_SIZE),
            rigid_props=sim_utils.UsdPhysicsRigidBodyCfg(),
            collision_props=sim_utils.UsdPhysicsCollisionCfg(),
            mass_props=sim_utils.MassCfg(mass=0.05),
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
    # goal point for the cube, in the base_link frame, above the table
    object_pose = mdp.UniformPoseCommandCfg(
        asset_name="robot",
        body_name="ee_link",
        resampling_time_range=(10.0, 10.0),  # longer than an episode, one goal per episode
        debug_vis=True,
        ranges=mdp.UniformPoseCommandCfg.Ranges(
            pos_x=(0.18, 0.32),
            pos_y=(-0.15, 0.15),
            pos_z=(0.08, 0.22),
            roll=(0.0, 0.0),
            pitch=(0.0, 0.0),
            yaw=(0.0, 0.0),
        ),
    )


@configclass
class ActionsCfg:
    arm_action = omni_mdp.IntegratedJointPositionActionCfg(
        asset_name="robot", joint_names=OMNIARM_ARM_JOINTS, max_velocity=1.0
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
        joint_vel = ObsTerm(func=mdp.joint_vel_rel, noise=Unoise(n_min=-0.01, n_max=0.01))
        object_position = ObsTerm(func=omni_mdp.object_position_in_robot_root_frame)
        target_object_position = ObsTerm(
            func=mdp.generated_commands, params={"command_name": "object_pose"}
        )
        actions = ObsTerm(func=mdp.last_action)

        def __post_init__(self):
            self.enable_corruption = True
            self.concatenate_terms = True

    policy: PolicyCfg = PolicyCfg()


@configclass
class EventCfg:
    reset_all = EventTerm(func=mdp.reset_scene_to_default, mode="reset")

    reset_arm = EventTerm(
        func=mdp.reset_joints_by_offset,
        mode="reset",
        params={
            "asset_cfg": SceneEntityCfg("robot", joint_names=OMNIARM_ARM_JOINTS),
            "position_range": (-0.1, 0.1),
            "velocity_range": (0.0, 0.0),
        },
    )

    reset_object_position = EventTerm(
        func=mdp.reset_root_state_uniform,
        mode="reset",
        params={
            "pose_range": {
                "x": (-0.05, 0.05),
                "y": (-0.12, 0.12),
                "z": (0.0, 0.0),
                "yaw": (-0.8, 0.8),
            },
            "velocity_range": {},
            "asset_cfg": SceneEntityCfg("object"),
        },
    )


@configclass
class RewardsCfg:
    reaching_object = RewTerm(
        func=omni_mdp.object_ee_distance, params={"std": 0.1, "offset": GRASP_OFFSET}, weight=1.0
    )

    lifting_object = RewTerm(
        func=omni_mdp.object_is_lifted, params={"minimal_height": LIFTED_Z}, weight=15.0
    )

    object_goal_tracking = RewTerm(
        func=omni_mdp.object_goal_distance,
        params={"std": 0.3, "minimal_height": LIFTED_Z, "command_name": "object_pose"},
        weight=16.0,
    )

    object_goal_tracking_fine = RewTerm(
        func=omni_mdp.object_goal_distance,
        params={"std": 0.05, "minimal_height": LIFTED_Z, "command_name": "object_pose"},
        weight=5.0,
    )

    action_rate = RewTerm(func=mdp.action_rate_l2, weight=-1e-4)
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
        self.episode_length_s = 8.0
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
