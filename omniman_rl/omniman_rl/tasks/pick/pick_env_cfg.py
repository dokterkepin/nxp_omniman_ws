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
the more reward. The gripper closes to 0.001 (task_settings.yaml, `pick:`), not fully, so the
motor does not overload. Home pose, cube area, table and lag come from task_settings.yaml.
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
from omniman_rl.tasks import settings as cfg
from omniman_rl.tasks.base_env_cfg import (
    BaseSceneCfg,
    SPAWN_X,
    CurriculumCfg as BaseCurriculumCfg,
    EventCfg as BaseEventCfg,
    OmniarmBaseEnvCfg,
)
from omniman_rl.tasks.scene import BASE_FRONT_X, GRASP_OFFSET, TABLE_GAP, TABLE_TOP_Z

R = cfg.PICK_REWARDS


def start_weight(name: str) -> float:
    """The weight a ramped penalty has at the first step (the final one when training resumes)."""
    return R[name] if cfg.PICK_RESUME else cfg.PICK_START[name]


FINGERS = list(OMNIARM_FINGER_JOINTS)
ARM_JOINTS = SceneEntityCfg("robot", joint_names=OMNIARM_ARM_JOINTS)
LEFT_FINGER = SceneEntityCfg("robot", joint_names=["gripper_prismatic_joint"])
# the cube counts as lifted (so not on the table any more) when its centre is this far above it
LIFTED = cfg.PICK_CUBE_HEIGHT / 2 + cfg.PICK_LIFTED_ABOVE_TABLE


@configclass
class PickSceneCfg(BaseSceneCfg):
    # the robot with the gains of the hardware (omniman_rl/assets/omniarm.py): the arm, the wrist
    # and the gripper fingers (stiffness 200, damping 10). Other tasks make the
    # fingers stiffer, this one does not.
    robot: ArticulationCfg = replace(
        OMNIARM_CFG,
        prim_path="{ENV_REGEX_NS}/Robot",
        init_state=ArticulationCfg.InitialStateCfg(joint_pos=cfg.HOME_JOINT_POS),
    )

    # the cube of this task (the base scene has a 5 cm cube)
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
        success_lift=cfg.PICK_SUCCESS_LIFT,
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
class EventCfg(BaseEventCfg):
    # the cube anywhere on the table, a third of the resets along one of its edges and a third in
    # one of its corners (within 2 cm of the end of the range), so the corners are learned too
    reset_object_position = EventTerm(
        func=omni_mdp.reset_cube_near_edges,
        mode="reset",
        params={
            "x_range": cfg.PICK_CUBE_X,
            "y_range": cfg.PICK_CUBE_Y,
            "yaw_range": (-cfg.PICK_CUBE_YAW, cfg.PICK_CUBE_YAW),
            "z_offset": cfg.TABLE_HEIGHT_RANDOM + 0.003,
            "edge_band": 0.02,
            "edge_share": 1.0 / 3.0,
            "corner_share": 1.0 / 3.0,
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
        func=omni_mdp.grasp_point_reach,
        weight=R["reach_precise"],
        params={"std": 0.007, **GRASP},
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
            "distance": cfg.PICK_CLOSE_DISTANCE,
            "edge_share": cfg.PICK_GRADE_EDGE_SHARE,
            **GRASP,
            **GRIPPER_ARGS,
        },
    )
    held = RewTerm(
        func=omni_mdp.cube_held,
        weight=R["held"],
        params={
            "command_name": "cube",
            "table_ramp": cfg.PICK_HELD_TABLE_RAMP,
            "grade_height": cfg.PICK_GRASP_HEIGHT,
            "grade_offset": GRASP_OFFSET,
            "grade_distance": cfg.PICK_HELD_DISTANCE,
            "edge_share": cfg.PICK_GRADE_EDGE_SHARE,
        },
    )
    # one-time bonus when the cube was held and lifted for hold_time: the episode ends there
    picked = RewTerm(
        func=mdp.is_terminated_term, weight=R["picked"], params={"term_keys": "cube_picked"}
    )
    # waiting at the cube without holding it costs more the longer it goes on
    hover = RewTerm(
        func=omni_mdp.HoverAtCube,
        weight=start_weight("hover"),
        params={
            "command_name": "cube",
            "distance": cfg.PICK_CLOSE_DISTANCE,
            "grace": cfg.PICK_HOVER_GRACE,
            "ramp": cfg.PICK_HOVER_RAMP,
            "height": cfg.PICK_GRASP_HEIGHT,
            "offset": GRASP_OFFSET,
        },
    )
    # no gripper movement (closing, or any open/close change) before the pads reached the cube
    gripper_early_move = RewTerm(
        func=omni_mdp.gripper_moved_early,
        weight=start_weight("gripper_early_move"),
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
        weight=start_weight("moving_at_cube"),
        params={"distance": cfg.PICK_CLOSE_DISTANCE, **GRASP},
    )
    # after the grasp every joint should stand still
    moving_when_held = RewTerm(
        func=omni_mdp.moving_when_held,
        weight=start_weight("moving_when_held"),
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
        weight=R["cube_pushed"],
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
    table_touch = RewTerm(
        func=omni_mdp.table_touch_penalty,
        weight=start_weight("table_touch"),
        params={"margin": cfg.PICK_TABLE_MARGIN},
    )
    # pushed over the table edge and fell: a high penalty and the episode ends
    cube_fell = RewTerm(
        func=mdp.is_terminated_term, weight=R["cube_fell"], params={"term_keys": "cube_fell"}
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
    cube_fell = DoneTerm(
        func=omni_mdp.cube_fell_off_table, params={"rest_height": cfg.PICK_CUBE_HEIGHT / 2}
    )
    table_pressed = DoneTerm(func=omni_mdp.table_pressed, params={"depth": cfg.PICK_TABLE_DEPTH})
    cube_picked = DoneTerm(func=omni_mdp.cube_picked, params={"command_name": "cube"})


ramp_term = omni_mdp.ramp_reward_weight


def ramp(name: str) -> dict:
    return {
        "term_name": name,
        "start": start_weight(name),
        "final": R[name],
        "num_steps": cfg.PICK_PENALTY_RAMP,
    }


@configclass
class CurriculumCfg(BaseCurriculumCfg):
    # the penalties that stop a policy from trying things rise slowly (see task_settings.yaml)
    gripper_early_move = CurrTerm(func=ramp_term, params=ramp("gripper_early_move"))
    moving_at_cube = CurrTerm(func=ramp_term, params=ramp("moving_at_cube"))
    moving_when_held = CurrTerm(func=ramp_term, params=ramp("moving_when_held"))
    table_touch = CurrTerm(func=ramp_term, params=ramp("table_touch"))
    hover = CurrTerm(func=ramp_term, params=ramp("hover"))
    joint_acc = CurrTerm(
        func=mdp.modify_reward_weight,
        params={"term_name": "joint_acc", "weight": cfg.PICK_JOINT_ACC_FINAL, "num_steps": 12000},
    )


@configclass
class OmniarmPickEnvCfg(OmniarmBaseEnvCfg):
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
        # the real table (25 x 23 cm, front edge 1 cm in front of the base)
        length, width = cfg.PICK_TABLE_SIZE
        table = self.scene.table
        table.spawn = replace(table.spawn, size=(length, width, table.spawn.size[2]))
        table.init_state = replace(
            table.init_state,
            pos=(BASE_FRONT_X + TABLE_GAP + length / 2, 0.0, table.init_state.pos[2]),
        )
