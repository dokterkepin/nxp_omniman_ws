"""Pick task for the Omniman arm, full reinforcement learning: reach the cube and grasp it.

No waypoints, no steps, no target pose, nothing scripted. The policy gets:

    arm joint position and velocity, the finger position, the cube as the camera read it once
    before the pick (position and yaw, a few mm and degrees off), and its own last actions

and it moves the 6 arm joints and opens or closes the gripper. It starts from the home pose, has to
come in on the cube without pushing it, line up the fingers, close and hold it. When the grasp
misses, nothing tells it: it sees its fingers closed on nothing and has to open and try again.
Lifting and placing is another policy, which starts from the grasped cube.

The rewards use only the cube and the gripper: the finger pads closer to the grasp point (the cube
centre a little higher, so the finger edge clears the table), fingers across two faces of the cube,
closing only with the pads at the cube, holding it, and no pushing or table touching. None of them
pays for standing still far away. The episode runs its full length: the sooner the cube is held,
the more reward. The gripper closes to 0.001 (approach_settings.yaml, `pick:`), not fully, so the
motor does not overload. Home pose, cube area, table and lag are those of the approach task.
All positions are in the base_link frame.
"""

import isaaclab.envs.mdp as mdp
import isaaclab.sim as sim_utils
from isaaclab.assets import ArticulationCfg, RigidObjectCfg
from isaaclab.managers import CurriculumTermCfg as CurrTerm
from isaaclab.managers import EventTermCfg as EventTerm
from isaaclab.managers import ObservationGroupCfg as ObsGroup
from isaaclab.managers import ObservationTermCfg as ObsTerm
from isaaclab.managers import RewardTermCfg as RewTerm
from isaaclab.managers import SceneEntityCfg
from isaaclab.managers import TerminationTermCfg as DoneTerm
from isaaclab.utils import configclass, replace
from isaaclab.utils.noise import UniformNoiseCfg as Unoise

from omniman_rl import mdp as omni_mdp
from omniman_rl.assets import OMNIARM_ARM_JOINTS, OMNIARM_CFG, OMNIARM_FINGER_JOINTS
from omniman_rl.tasks.approach import settings as cfg
from omniman_rl.tasks.approach.approach_env_cfg import (
    ApproachSceneCfg,
    SPAWN_X,
    CurriculumCfg as ApproachCurriculumCfg,
    EventCfg as ApproachEventCfg,
    OmniarmApproachEnvCfg,
)
from omniman_rl.tasks.lift.lift_env_cfg import GRASP_OFFSET, TABLE_TOP_Z

R = cfg.PICK_REWARDS
FINGERS = list(OMNIARM_FINGER_JOINTS)
ARM_JOINTS = SceneEntityCfg("robot", joint_names=OMNIARM_ARM_JOINTS)
LEFT_FINGER = SceneEntityCfg("robot", joint_names=["gripper_prismatic_joint"])
# the cube counts as lifted (so not on the table any more) when its centre is this far above it
LIFTED = cfg.PICK_CUBE_HEIGHT / 2 + cfg.PICK_LIFTED_ABOVE_TABLE


@configclass
class PickSceneCfg(ApproachSceneCfg):
    # the robot with the gains of the hardware (omniman_rl/assets/omniarm.py): the arm, the wrist
    # and the gripper fingers (stiffness 200, damping 10). The approach and lift tasks make the
    # fingers stiffer, this one does not.
    robot: ArticulationCfg = replace(
        OMNIARM_CFG,
        prim_path="{ENV_REGEX_NS}/Robot",
        init_state=ArticulationCfg.InitialStateCfg(joint_pos=cfg.HOME_JOINT_POS),
    )

    # the cube of this task (the approach and lift tasks keep their 5 cm cube)
    object = RigidObjectCfg(
        prim_path="{ENV_REGEX_NS}/Object",
        init_state=RigidObjectCfg.InitialStateCfg(
            pos=(SPAWN_X, 0.0, TABLE_TOP_Z + cfg.PICK_CUBE_HEIGHT / 2)
        ),
        spawn=sim_utils.CuboidCfg(
            size=(cfg.PICK_CUBE_SIZE, cfg.PICK_CUBE_SIZE, cfg.PICK_CUBE_HEIGHT),
            rigid_props=sim_utils.UsdPhysicsRigidBodyCfg(),
            collision_props=sim_utils.UsdPhysicsCollisionCfg(),
            mass_props=sim_utils.MassCfg(mass=0.08),
            physics_material=sim_utils.RigidBodyMaterialCfg(
                static_friction=1.0, dynamic_friction=1.0
            ),
            visual_material=sim_utils.PreviewSurfaceCfg(diffuse_color=(0.1, 0.5, 0.9)),
        ),
    )


@configclass
class CommandsCfg:
    # not a target: what the simulation knows about the cube (see omniman_rl.mdp.cube_reading)
    cube = omni_mdp.CubeReadingCfg(
        cube_size=cfg.PICK_CUBE_HEIGHT,  # its height: the centre is half of it above the table
        grasp_offset=GRASP_OFFSET,
        held_distance=cfg.PICK_HELD_DISTANCE,
        grasp_height=cfg.PICK_GRASP_HEIGHT,
        held_finger_band=cfg.PICK_HELD_BAND,
        hold_steps=cfg.PICK_HOLD_STEPS,
        seen_position_noise=cfg.PICK_SEEN_POSITION_NOISE,
        seen_yaw_noise=cfg.PICK_SEEN_YAW_NOISE,
    )


@configclass
class ActionsCfg:
    arm_action = omni_mdp.IntegratedJointPositionActionCfg(
        asset_name="robot",
        joint_names=OMNIARM_ARM_JOINTS,
        max_velocity=cfg.PICK_MAX_JOINT_SPEED,
        lag_range=cfg.ARM_LAG_RANGE,
        velocity_noise=cfg.PICK_ARM_VELOCITY_NOISE,
        acceleration_noise=cfg.PICK_ARM_ACCELERATION_NOISE,
    )
    # a negative action closes the gripper, a positive one opens it
    gripper_action = mdp.BinaryJointPositionActionCfg(
        asset_name="robot",
        joint_names=FINGERS,
        open_command_expr=dict(zip(FINGERS, cfg.GRIPPER_OPEN)),
        close_command_expr=dict(zip(FINGERS, cfg.PICK_GRIPPER_GRIP)),
    )


@configclass
class ObservationsCfg:
    @configclass
    class PolicyCfg(ObsGroup):
        joint_pos = ObsTerm(
            func=mdp.joint_pos_rel,
            noise=Unoise(n_min=-0.01, n_max=0.01),
            params={"asset_cfg": ARM_JOINTS},
        )
        joint_vel = ObsTerm(
            func=mdp.joint_vel_rel,
            noise=Unoise(
                n_min=-cfg.PICK_VELOCITY_READING_NOISE, n_max=cfg.PICK_VELOCITY_READING_NOISE
            ),
            params={"asset_cfg": ARM_JOINTS},
        )
        # the finger position tells it whether it holds the cube (stopped at 0.015) or closed on
        # nothing (goes on to 0.001)
        finger_pos = ObsTerm(
            func=mdp.joint_pos,
            noise=Unoise(n_min=-0.0005, n_max=0.0005),
            params={"asset_cfg": LEFT_FINGER},
        )
        # read once before the pick, the same for the whole episode
        cube_position = ObsTerm(func=omni_mdp.cube_seen_position, params={"command_name": "cube"})
        cube_yaw = ObsTerm(func=omni_mdp.cube_seen_yaw_mod90, params={"command_name": "cube"})
        actions = ObsTerm(func=omni_mdp.last_action_clipped)

        def __post_init__(self):
            self.enable_corruption = True
            self.concatenate_terms = True

    policy: PolicyCfg = PolicyCfg()


@configclass
class EventCfg(ApproachEventCfg):
    reset_object_position = EventTerm(
        func=mdp.reset_root_state_uniform,
        mode="reset",
        params={
            "pose_range": {
                "x": (cfg.CUBE_X[0] - SPAWN_X, cfg.CUBE_X[1] - SPAWN_X),
                "y": (cfg.CUBE_Y[0], cfg.CUBE_Y[1]),
                "z": (cfg.TABLE_HEIGHT_RANDOM + 0.003, cfg.TABLE_HEIGHT_RANDOM + 0.003),
                "yaw": (-cfg.PICK_CUBE_YAW, cfg.PICK_CUBE_YAW),
            },
            "velocity_range": {},
            "asset_cfg": SceneEntityCfg("object"),
        },
    )

    finger_friction = EventTerm(
        func=mdp.randomize_rigid_body_material,
        mode="startup",
        params={
            "asset_cfg": SceneEntityCfg(
                "robot", body_names=["left_finger_link", "right_finger_link"]
            ),
            "static_friction_range": (1.2, 2.0),
            "dynamic_friction_range": (1.2, 2.0),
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


GRIPPER_ARGS = {"open_value": cfg.GRIPPER_OPEN[0], "closed_value": cfg.PICK_GRIPPER_GRIP[0]}
GRASP = {"height": cfg.PICK_GRASP_HEIGHT, "offset": GRASP_OFFSET}


@configclass
class RewardsCfg:
    # getting there: far, near and to the millimetre, plus a pull that never goes flat
    reach = RewTerm(
        func=omni_mdp.grasp_point_reach, weight=R["reach"], params={"std": 0.1, **GRASP}
    )
    reach_fine = RewTerm(
        func=omni_mdp.grasp_point_reach, weight=R["reach_fine"], params={"std": 0.02, **GRASP}
    )
    reach_precise = RewTerm(
        func=omni_mdp.grasp_point_reach, weight=R["reach_precise"], params={"std": 0.007, **GRASP}
    )
    reach_distance = RewTerm(
        func=omni_mdp.grasp_point_distance, weight=R["reach_distance"], params=dict(GRASP)
    )
    # fingers across two faces of the cube (its yaw modulo 90 degrees), weighted by closeness
    yaw_align = RewTerm(
        func=omni_mdp.gripper_object_yaw_alignment,
        weight=R["yaw_align"],
        params={"std": 0.08, "offset": GRASP_OFFSET},
    )
    # close only at the cube, then hold it
    closed_at_cube = RewTerm(
        func=omni_mdp.closed_at_cube,
        weight=R["closed_at_cube"],
        params={
            "command_name": "cube",
            "distance": cfg.PICK_CLOSE_DISTANCE,
            **GRASP,
            **GRIPPER_ARGS,
        },
    )
    held = RewTerm(
        func=omni_mdp.cube_held,
        weight=R["held"],
        params={"command_name": "cube", "table_ramp": cfg.PICK_HELD_TABLE_RAMP},
    )
    # a small lift while held earns more, up to lift_height
    lifted_held = None if not R["lifted_held"] else RewTerm(
        func=omni_mdp.cube_lifted_while_held,
        weight=R["lifted_held"],
        params={"command_name": "cube", "height": R["lift_height"], "max_height": R["lift_max"]},
    )
    # no gripper movement (closing, or any open/close change) before the pads reached the cube
    gripper_early_move = RewTerm(
        func=omni_mdp.gripper_moved_early,
        weight=R["gripper_early_move"],
        params={
            "distance": cfg.PICK_GRIPPER_STILL_DISTANCE,
            "max_speed": cfg.PICK_CLOSE_MAX_JOINT_SPEED,
            **GRASP,
            **GRIPPER_ARGS,
        },
    )
    # once the pads are at the cube the arm should be still, not moving around on the table
    moving_at_cube = RewTerm(
        func=omni_mdp.moving_at_cube,
        weight=R["moving_at_cube"],
        params={"distance": cfg.PICK_CLOSE_DISTANCE, **GRASP},
    )
    # after the grasp every joint should stand still
    moving_when_held = RewTerm(
        func=omni_mdp.moving_when_held,
        weight=R["moving_when_held"],
        params={"command_name": "cube"},
    )
    empty_close = RewTerm(
        func=omni_mdp.closed_on_nothing,
        weight=R["empty_close"],
        params={"command_name": "cube", "below": cfg.PICK_EMPTY_FINGER, **GRIPPER_ARGS},
    )

    # the cube stays on the table where it is, the gripper stays off the table
    cube_pushed = RewTerm(
        func=omni_mdp.object_pushed_on_table_penalty,
        weight=R["cube_pushed"] * cfg.PICK_PENALTY_START,
        params={
            "tolerance": cfg.PICK_PUSH_TOLERANCE,
            "above_table": LIFTED,
            "command_name": "cube",
        },
    )
    cube_lost = RewTerm(
        func=mdp.is_terminated_term,
        weight=R["cube_lost"],
        params={"term_keys": "cube_pushed_away"},
    )
    # lifted in the gripper and then dropped: a high penalty and the episode ends
    cube_dropped = None if not R["cube_dropped"] else RewTerm(
        func=mdp.is_terminated_term, weight=R["cube_dropped"], params={"term_keys": "cube_dropped"}
    )
    table_touch = RewTerm(
        func=omni_mdp.table_touch_penalty,
        weight=R["table_touch"] * cfg.PICK_PENALTY_START,
        params={"margin": cfg.PICK_TABLE_MARGIN},
    )
    table_lost = RewTerm(
        func=mdp.is_terminated_term,
        weight=R["table_lost"],
        params={"term_keys": "table_pressed"},
    )

    # jitter: the joint acceleration (and the action change) costs, more and more while training
    joint_acc = RewTerm(
        func=mdp.joint_acc_l2,
        weight=cfg.PICK_JOINT_ACC_FINAL if cfg.PICK_RESUME else R["joint_acc"],
        params={"asset_cfg": ARM_JOINTS},
    )
    action_rate = RewTerm(func=mdp.action_rate_l2, weight=-5e-2 if cfg.PICK_RESUME else -1e-4)
    action_limit = RewTerm(func=omni_mdp.action_out_of_range, weight=-1e-2)
    joint_vel = RewTerm(
        func=mdp.joint_vel_l2,
        weight=-5e-2 if cfg.PICK_RESUME else -1e-4,
        params={"asset_cfg": ARM_JOINTS},
    )


@configclass
class TerminationsCfg:
    time_out = DoneTerm(func=mdp.time_out, time_out=True)
    cube_pushed_away = DoneTerm(
        func=omni_mdp.object_pushed_on_table,
        params={"threshold": cfg.PICK_PUSH_LIMIT, "above_table": LIFTED, "command_name": "cube"},
    )
    cube_dropped = (
        DoneTerm(func=omni_mdp.cube_dropped, params={"command_name": "cube"})
        if R["cube_dropped"]
        else None
    )
    table_pressed = DoneTerm(func=omni_mdp.table_pressed, params={"depth": cfg.PICK_TABLE_DEPTH})


MID_SHARE = 0.3 if cfg.PICK_PENALTY_START < 1 else 1.0


def _penalty_stage(term, final, share, steps):
    return CurrTerm(
        func=mdp.modify_reward_weight,
        params={"term_name": term, "weight": final * share, "num_steps": steps},
    )


@configclass
class CurriculumCfg(ApproachCurriculumCfg):
    joint_acc = CurrTerm(
        func=mdp.modify_reward_weight,
        params={"term_name": "joint_acc", "weight": cfg.PICK_JOINT_ACC_FINAL, "num_steps": 12000},
    )
    # with PICK_PENALTY_START below 1 the push and table penalties rise in two steps (about 500 and
    # 1500 iterations); at 1.0 these only set the weight it already has
    cube_pushed_mid = _penalty_stage("cube_pushed", R["cube_pushed"], MID_SHARE, 12000)
    cube_pushed_full = _penalty_stage("cube_pushed", R["cube_pushed"], 1.0, 36000)
    table_touch_mid = _penalty_stage("table_touch", R["table_touch"], MID_SHARE, 12000)
    table_touch_full = _penalty_stage("table_touch", R["table_touch"], 1.0, 36000)


@configclass
class OmniarmPickEnvCfg(OmniarmApproachEnvCfg):
    scene: PickSceneCfg = PickSceneCfg(num_envs=4096, env_spacing=cfg.ENV_SPACING)
    observations: ObservationsCfg = ObservationsCfg()
    actions: ActionsCfg = ActionsCfg()
    commands: CommandsCfg = CommandsCfg()
    rewards: RewardsCfg = RewardsCfg()
    terminations: TerminationsCfg = TerminationsCfg()
    events: EventCfg = EventCfg()
    curriculum: CurriculumCfg = CurriculumCfg()

    def __post_init__(self):
        super().__post_init__()
        self.episode_length_s = cfg.PICK_EPISODE_LENGTH
