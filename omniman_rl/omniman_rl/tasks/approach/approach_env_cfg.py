"""Approach task for the Omniman arm: move the gripper to waypoints around a cube, exactly.

The cube stands on the table and must not be pushed. The gripper is open the whole time, the robot
side closes it. The policy follows a pose command (position and gripper pitch/yaw of ee_link,
see omniman_rl.mdp.commands) that steps through four waypoints:

    pregrasp (behind the cube, along the tool axis) -> grasp (pads around the cube)
    -> lift (straight up) -> place (a spot on the table ahead of or behind the cube)

Precision before speed: the joint speed limit is 0.5 rad/s, the position reward is sharp down to
7 mm, standing still at the waypoint is rewarded, and every centimetre the cube is pushed costs a
lot (pushing it 4 cm ends the episode). The arm lags its command by a random 0.03 to 0.22 s and the
table height varies by +-2 cm, like in the lift task. Starts from the home pose of the real arm.

The policy does not see the cube, only the waypoint (which already contains the cube position).
All positions are in the base_link frame.
"""

import isaaclab.envs.mdp as mdp
from isaaclab.actuators import ImplicitActuatorCfg
from isaaclab.assets import ArticulationCfg
from isaaclab.cloner.clone_plan import grid_transforms
from isaaclab.envs import ManagerBasedRLEnvCfg
from isaaclab.managers import CurriculumTermCfg as CurrTerm
from isaaclab.managers import EventTermCfg as EventTerm
from isaaclab.managers import ObservationGroupCfg as ObsGroup
from isaaclab.managers import ObservationTermCfg as ObsTerm
from isaaclab.managers import RewardTermCfg as RewTerm
from isaaclab.managers import SceneEntityCfg
from isaaclab.managers import TerminationTermCfg as DoneTerm
from isaaclab.utils import configclass, replace
from isaaclab.utils.noise import UniformNoiseCfg as Unoise
from isaaclab.visualizers import TrackingCameraCfg, VisualizerCfg

from omniman_rl import mdp as omni_mdp
from omniman_rl.assets import OMNIARM_ARM_JOINTS, OMNIARM_CFG, OMNIARM_FINGER_JOINTS
from omniman_rl.tasks.approach import settings as cfg
from omniman_rl.tasks.approach.settings import CUBE_X, CUBE_Y, HOME_JOINT_POS, TABLE_HEIGHT_RANDOM
from omniman_rl.tasks.lift.lift_env_cfg import (
    CUBE_SIZE,
    GRASP_OFFSET,
    LiftPhysicsCfg,
    LiftSceneCfg,
)

SPAWN_X = (0.17 + 0.44) / 2  # where LiftSceneCfg puts the cube before the reset moves it


@configclass
class ApproachSceneCfg(LiftSceneCfg):
    robot: ArticulationCfg = replace(
        OMNIARM_CFG,
        prim_path="{ENV_REGEX_NS}/Robot",
        init_state=ArticulationCfg.InitialStateCfg(joint_pos=HOME_JOINT_POS),
        actuators={
            **OMNIARM_CFG.actuators,
            "gripper_hold": ImplicitActuatorCfg(
                joint_names_expr=OMNIARM_FINGER_JOINTS,
                joint_effort_limit=10.0,
                stiffness=1000.0,
                damping=20.0,
            ),
        },
    )


@configclass
class CommandsCfg:
    ee_pose = omni_mdp.CubePoseCommandCfg(
        asset_name="robot",
        body_name="ee_link",
        resampling_time_range=cfg.WAYPOINT_TIME,  # about three waypoints per episode
        grasp_height_offset=cfg.GRASP_HEIGHT_OFFSET,
        pregrasp_distance=cfg.PREGRASP_DISTANCE,
        lift_height=cfg.LIFT_HEIGHT,
        place_ahead=cfg.PLACE_AHEAD,
        place_x_range=cfg.PLACE_X_RANGE,
        place_spread=cfg.PLACE_SPREAD,
        place_y_limit=cfg.PLACE_Y_LIMIT,
        pitch_x=cfg.PITCH_X,
        pitch_min=cfg.PITCH_MIN,
        pitch_max=cfg.PITCH_MAX,
        pitch_fraction=cfg.PITCH_FRACTION,
        debug_vis=True,
        cube_size=CUBE_SIZE,
        grasp_offset=GRASP_OFFSET,
        position_success_threshold=0.01,
        orientation_success_threshold=0.15,
        # only used for the warning box on the robot side: where waypoints can be
        ranges=mdp.UniformPoseCommandCfg.Ranges(
            pos_x=(0.15, 0.45),
            pos_y=(-0.14, 0.14),
            pos_z=(0.10, 0.36),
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
        max_velocity=cfg.MAX_JOINT_SPEED,
        lag_range=cfg.ARM_LAG_RANGE,
        # the gripper stays fully open (5.8 cm between the pads), the robot side closes it
        hold_joints=["gripper_prismatic_joint", "right_finger_prismatic_joint"],
        hold_positions=list(cfg.GRIPPER_OPEN),
    )


@configclass
class ObservationsCfg:
    @configclass
    class PolicyCfg(ObsGroup):
        joint_pos = ObsTerm(
            func=mdp.joint_pos_rel,
            noise=Unoise(n_min=-0.01, n_max=0.01),
            params={"asset_cfg": SceneEntityCfg("robot", joint_names=OMNIARM_ARM_JOINTS)},
        )
        joint_vel = ObsTerm(
            func=mdp.joint_vel_rel,
            noise=Unoise(n_min=-0.05, n_max=0.05),
            params={"asset_cfg": SceneEntityCfg("robot", joint_names=OMNIARM_ARM_JOINTS)},
        )
        pose_command = ObsTerm(func=mdp.generated_commands, params={"command_name": "ee_pose"})
        actions = ObsTerm(func=omni_mdp.last_action_clipped)

        def __post_init__(self):
            self.enable_corruption = True
            self.concatenate_terms = True

    policy: PolicyCfg = PolicyCfg()


@configclass
class EventCfg:
    reset_all = EventTerm(func=mdp.reset_scene_to_default, mode="reset")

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
            "position_range": (-cfg.HOME_RANDOM, cfg.HOME_RANDOM),
            "velocity_range": (0.0, 0.0),
        },
    )

    reset_object_position = EventTerm(
        func=mdp.reset_root_state_uniform,
        mode="reset",
        params={
            "pose_range": {
                # the cube spawns at the middle of the lift task area
                "x": (CUBE_X[0] - SPAWN_X, CUBE_X[1] - SPAWN_X),
                "y": (CUBE_Y[0], CUBE_Y[1]),
                "z": (TABLE_HEIGHT_RANDOM + 0.003, TABLE_HEIGHT_RANDOM + 0.003),
                "yaw": (0.0, 0.0),  # the cube always stands straight
            },
            "velocity_range": {},
            "asset_cfg": SceneEntityCfg("object"),
        },
    )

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


ARM = SceneEntityCfg("robot", body_names=["ee_link"])
ARM_JOINTS = SceneEntityCfg("robot", joint_names=OMNIARM_ARM_JOINTS)


@configclass
class RewardsCfg:
    # getting there: coarse, fine and to the millimetre
    position_coarse = RewTerm(
        func=mdp.position_command_error_tanh,
        weight=cfg.REWARDS["position_coarse"],
        params={"std": 0.1, "command_name": "ee_pose", "asset_cfg": ARM},
    )
    position_fine = RewTerm(
        func=mdp.position_command_error_tanh,
        weight=cfg.REWARDS["position_fine"],
        params={"std": 0.02, "command_name": "ee_pose", "asset_cfg": ARM},
    )
    position_precise = RewTerm(
        func=mdp.position_command_error_tanh,
        weight=cfg.REWARDS["position_precise"],
        params={"std": 0.007, "command_name": "ee_pose", "asset_cfg": ARM},
    )
    # every centimetre away costs, however far: no flat spot where only the angle is worth anything
    position_distance = RewTerm(
        func=mdp.position_command_error,
        weight=cfg.REWARDS["position_distance"],
        params={"command_name": "ee_pose", "asset_cfg": ARM},
    )
    # the gripper angle matters as much as the position: 4 mm of room per side at the cube
    orientation_distance = RewTerm(
        func=omni_mdp.orientation_angle_error,
        weight=cfg.REWARDS["orientation_distance"],
        params={"command_name": "ee_pose", "asset_cfg": ARM},
    )
    orientation = RewTerm(
        func=omni_mdp.orientation_tracking_tanh,
        weight=cfg.REWARDS["orientation"],
        params={"std": 0.3, "command_name": "ee_pose", "asset_cfg": ARM},
    )
    orientation_fine = RewTerm(
        func=omni_mdp.orientation_tracking_tanh,
        weight=cfg.REWARDS["orientation_fine"],
        params={"std": 0.05, "command_name": "ee_pose", "asset_cfg": ARM},
    )
    # the robot side waits at every waypoint: arrive and stand still
    hold = RewTerm(
        func=omni_mdp.pose_hold,
        weight=cfg.REWARDS["hold"],
        params={
            "std": 0.01,
            "command_name": "ee_pose",
            "asset_cfg": ARM,
            "joint_cfg": ARM_JOINTS,
        },
    )

    # the cube stays where it is
    cube_pushed = RewTerm(
        func=omni_mdp.object_pushed_penalty,
        weight=cfg.REWARDS["cube_pushed"],
        params={"tolerance": cfg.CUBE_PUSH_TOLERANCE},
    )
    cube_lost = RewTerm(
        func=mdp.is_terminated_term,
        weight=cfg.REWARDS["cube_lost"],
        params={"term_keys": "cube_pushed_away"},
    )

    # the gripper stays off the table
    table_touch = RewTerm(
        func=omni_mdp.table_touch_penalty,
        weight=cfg.REWARDS["table_touch"],
        params={"margin": cfg.TABLE_MARGIN},
    )
    table_lost = RewTerm(
        func=mdp.is_terminated_term,
        weight=cfg.REWARDS["table_lost"],
        params={"term_keys": "table_pressed"},
    )

    action_rate = RewTerm(func=mdp.action_rate_l2, weight=-1e-4)
    action_limit = RewTerm(func=omni_mdp.action_out_of_range, weight=-1e-2)
    joint_vel = RewTerm(func=mdp.joint_vel_l2, weight=-1e-4, params={"asset_cfg": ARM_JOINTS})


@configclass
class TerminationsCfg:
    time_out = DoneTerm(func=mdp.time_out, time_out=True)
    cube_pushed_away = DoneTerm(
        func=omni_mdp.object_pushed, params={"threshold": cfg.CUBE_PUSH_LIMIT}
    )
    table_pressed = DoneTerm(func=omni_mdp.table_pressed, params={"depth": cfg.TABLE_DEPTH})


@configclass
class CurriculumCfg:
    action_rate = CurrTerm(
        func=mdp.modify_reward_weight,
        params={"term_name": "action_rate", "weight": -5e-2, "num_steps": 12000},
    )
    joint_vel = CurrTerm(
        func=mdp.modify_reward_weight,
        params={"term_name": "joint_vel", "weight": -5e-2, "num_steps": 12000},
    )


@configclass
class OmniarmApproachEnvCfg(ManagerBasedRLEnvCfg):
    scene: ApproachSceneCfg = ApproachSceneCfg(num_envs=4096, env_spacing=cfg.ENV_SPACING)
    observations: ObservationsCfg = ObservationsCfg()
    actions: ActionsCfg = ActionsCfg()
    commands: CommandsCfg = CommandsCfg()
    rewards: RewardsCfg = RewardsCfg()
    terminations: TerminationsCfg = TerminationsCfg()
    events: EventCfg = EventCfg()
    curriculum: CurriculumCfg = CurriculumCfg()

    def __post_init__(self):
        self.decimation = 4  # 30 Hz control
        self.episode_length_s = cfg.EPISODE_LENGTH
        self.sim.dt = 1 / 120
        # with --viz the viewer draws only a few arms, every third control step, so it stays light
        self.sim.render_interval = self.decimation * cfg.RENDER_EVERY
        self.sim.physics = LiftPhysicsCfg()
        self.sim.visualizer_cfgs = VisualizerCfg(
            max_visible_envs=len(cfg.VISIBLE_ENVS),
            visible_env_indices=list(cfg.VISIBLE_ENVS),
            randomly_sample_visible_envs=False,
            focal_length=cfg.CAMERA_FOCAL_LENGTH,
            cameras=[
                TrackingCameraCfg(
                    eye=cfg.CAMERA_EYE,
                    lookat=cfg.CAMERA_LOOKAT,
                    focal_length=cfg.CAMERA_FOCAL_LENGTH,
                    env_index=cfg.CAMERA_ENV,
                )
            ],
        )
        self.set_viewer_num_envs(cfg.VIEWER_NUM_ENVS)

    def set_viewer_num_envs(self, num_envs: int):
        """Start the window next to the robots: where they stand depends on how many there are."""
        origins, _ = grid_transforms(num_envs, self.scene.env_spacing)
        origin = origins[min(cfg.CAMERA_ENV, num_envs - 1)]
        self.sim.visualizer_cfgs.eye = tuple(float(v) for v in origin + cfg.CAMERA_EYE)
        self.sim.visualizer_cfgs.lookat = tuple(float(v) for v in origin + cfg.CAMERA_LOOKAT)
