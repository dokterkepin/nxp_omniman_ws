"""Place task for the Omniman arm: carry the cube to a target and open the gripper there.

Full reinforcement learning, a separate policy that continues from the pick policy. Pick stops
once the cube is held, so every episode starts from a recorded pick end state
(data/held_states.npz, made with pick v4): the arm at the pick spot, the cube in the gripper,
resting on the table. The robot side hands over a target (the cube centre, with the tool pitched
down by a set angle), the policy moves the 6 arm joints and opens or closes the gripper. It has
to lift the cube, reach the target and open the gripper there: not before, and not while the arm
is still moving. Whether the cube falls after the release does not matter, and the way back home
is the robot side's job. One fixed target (approach_settings.yaml, `place:`). All positions are
in the base_link frame.
"""

from pathlib import Path

import isaaclab.envs.mdp as mdp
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
from omniman_rl.assets import OMNIARM_ARM_JOINTS, OMNIARM_FINGER_JOINTS
from omniman_rl.tasks.approach import settings as cfg
from omniman_rl.tasks.approach.approach_env_cfg import (
    CurriculumCfg as ApproachCurriculumCfg,
    OmniarmApproachEnvCfg,
)
from omniman_rl.tasks.pick.pick_env_cfg import EventCfg as PickEventCfg, PickSceneCfg
from omniman_rl.tasks.scene import BASE_FRONT_X, GRASP_OFFSET, TABLE_GAP

HELD_STATES = str(Path(__file__).parent / "data" / "held_states.npz")

R = cfg.PLACE_REWARDS
FINGERS = list(OMNIARM_FINGER_JOINTS)
ARM = SceneEntityCfg("robot", body_names=["ee_link"])
ARM_JOINTS = SceneEntityCfg("robot", joint_names=OMNIARM_ARM_JOINTS)
LEFT_FINGER = SceneEntityCfg("robot", joint_names=["gripper_prismatic_joint"])


@configclass
class PlaceSceneCfg(PickSceneCfg):
    """The pick scene: the robot, the table and the same cube (size, mass and friction)."""


@configclass
class CommandsCfg:
    ee_pose = omni_mdp.PlaceTargetCommandCfg(
        asset_name="robot",
        body_name="ee_link",
        resampling_time_range=(1.0e6, 1.0e6),  # one target per episode
        debug_vis=True,
        targets=cfg.PLACE_TARGETS,
        cube_offset=cfg.PLACE_CUBE_IN_GRIPPER,
        target_pitch=cfg.PLACE_TARGET_PITCH,
        # where the target can be: the robot side checks the target against it
        ranges=mdp.UniformPoseCommandCfg.Ranges(
            pos_x=(min(t[0] for t in cfg.PLACE_TARGETS), max(t[0] for t in cfg.PLACE_TARGETS)),
            pos_y=(min(t[1] for t in cfg.PLACE_TARGETS), max(t[1] for t in cfg.PLACE_TARGETS)),
            pos_z=(min(t[2] for t in cfg.PLACE_TARGETS), max(t[2] for t in cfg.PLACE_TARGETS)),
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
        max_velocity=cfg.PICK_MAX_JOINT_SPEED,
        lag_range=cfg.ARM_LAG_RANGE,
        velocity_noise=cfg.PICK_ARM_VELOCITY_NOISE,
        acceleration_noise=cfg.PICK_ARM_ACCELERATION_NOISE,
    )
    # a negative action closes the gripper (on the cube), a positive one opens it
    gripper_action = mdp.BinaryJointPositionActionCfg(
        asset_name="robot",
        joint_names=FINGERS,
        open_command_expr=dict(zip(FINGERS, cfg.GRIPPER_OPEN)),
        close_command_expr=dict(zip(FINGERS, cfg.PLACE_GRIPPER_CLOSED)),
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
        finger_pos = ObsTerm(
            func=mdp.joint_pos,
            noise=Unoise(n_min=-0.0005, n_max=0.0005),
            params={"asset_cfg": LEFT_FINGER},
        )
        pose_command = ObsTerm(func=mdp.generated_commands, params={"command_name": "ee_pose"})
        actions = ObsTerm(func=omni_mdp.last_action_clipped)

        def __post_init__(self):
            self.enable_corruption = True
            self.concatenate_terms = True

    policy: PolicyCfg = PolicyCfg()


@configclass
class EventCfg(PickEventCfg):
    # the pick physics (finger friction, cube mass and friction) stay; the reset puts the arm, the
    # cube and the table where the pick policy stopped
    reset_table = None
    reset_arm = None
    reset_object_position = EventTerm(
        func=omni_mdp.reset_to_held_state,
        mode="reset",
        params={
            "path": HELD_STATES,
        },
    )


GRIPPER_ARGS = {
    "open_value": cfg.GRIPPER_OPEN[0],
    "closed_value": cfg.PLACE_FINGER_HELD,
    "finger_cfg": LEFT_FINGER,
}


@configclass
class RewardsCfg:
    # one weak pull towards the goal (about 10 cm), on the cube: it only shows the arm which
    # way the
    # target is. The rewards that matter are within 1 cm
    position_coarse = RewTerm(
        func=omni_mdp.cube_goal_error_tanh,
        weight=R["position_coarse"],
        params={"std": 0.1, "command_name": "ee_pose"},
    )
    # once the cube has been near the goal, going back out costs: the distance beyond the
    # nearest it
    # has been to it so far in the episode
    regress = RewTerm(
        func=omni_mdp.RegressFromBest,
        weight=R["regress"],
        params={"command_name": "ee_pose", "margin": cfg.PLACE_REGRESS_MARGIN},
    )
    # it has to keep getting nearer: every step without a new nearest distance counts, and after a
    # second the cost grows. Not counted once the cube is within 1 cm of the goal
    stalled = RewTerm(
        func=omni_mdp.StalledAwayFromGoal,
        weight=cfg.PLACE_STALLED_START,
        params={
            "command_name": "ee_pose",
            "min_gain": cfg.PLACE_STALL_MIN_GAIN,
            "grace": cfg.PLACE_STALL_GRACE,
            "ramp": cfg.PLACE_STALL_RAMP,
            "exempt": cfg.PLACE_RING_INNER,
        },
    )
    # a straight-line cost on the distance: the same pull at 10 cm as at 1 cm
    position_distance = RewTerm(
        func=omni_mdp.cube_goal_error,
        weight=R["position_distance"],
        params={"command_name": "ee_pose"},
    )
    # a slope between the weak pull and the 1 cm reward (about 3 cm scale), so the arm has
    # something to
    # follow from 6 cm in
    position_mid = RewTerm(
        func=omni_mdp.cube_goal_error_tanh,
        weight=R["position_mid"],
        params={"std": 0.03, "command_name": "ee_pose"},
    )
    # the cube at the goal to the millimetre: nothing pays for being nearer than that
    position_fine = RewTerm(
        func=omni_mdp.cube_goal_error_tanh,
        weight=R["position_fine"],
        params={"std": 0.002, "command_name": "ee_pose"},
    )
    position_precise = RewTerm(
        func=omni_mdp.cube_goal_error_tanh,
        weight=R["position_precise"],
        params={"std": 0.007, "command_name": "ee_pose"},
    )
    # a reward in rings (about 17 and 6 degrees) that grows the closer the tool is to flat (axis
    # horizontal, towards the target), and a cost for the angle off flat that grows with training
    orientation = RewTerm(
        func=omni_mdp.orientation_tracking_tanh,
        weight=R["orientation"],
        params={"std": 0.3, "command_name": "ee_pose", "asset_cfg": ARM},
    )
    orientation_fine = RewTerm(
        func=omni_mdp.orientation_tracking_tanh,
        weight=R["orientation_fine"],
        params={"std": 0.1, "command_name": "ee_pose", "asset_cfg": ARM},
    )
    orientation_distance = RewTerm(
        func=omni_mdp.orientation_angle_error,
        weight=cfg.PLACE_ORIENTATION_START,
        params={"command_name": "ee_pose", "asset_cfg": ARM},
    )
    hold = RewTerm(
        func=omni_mdp.hold_cube_at_goal,
        weight=R["hold"],
        params={"std": 0.01, "command_name": "ee_pose", "joint_cfg": ARM_JOINTS},
    )

    # a release (the gripper open AND the cube dropped out of it) pays only with the CUBE
    # within 1 cm
    # of the target, and most at exactly the target (a peak that rises in a straight line from
    # 1 cm).
    # Opening before the target costs
    released_ring_inner = RewTerm(
        func=omni_mdp.released_at_target,
        weight=R["released_ring_inner"],
        params={
            "command_name": "ee_pose",
            "distance": cfg.PLACE_RING_INNER,
            "asset_cfg": ARM,
            "grasp_offset": GRASP_OFFSET,
            "free_distance": cfg.PLACE_CUBE_FREE_DISTANCE,
            **GRIPPER_ARGS,
        },
    )
    # opening the gripper while the cube is within about 3 cm of the goal: the first step
    # towards a release
    opening_near = RewTerm(
        func=omni_mdp.opening_near_goal,
        weight=R["opening_near"],
        params={
            "command_name": "ee_pose",
            "std": 0.03,
            "open_value": GRIPPER_ARGS["open_value"],
            "closed_value": GRIPPER_ARGS["closed_value"],
            "finger_cfg": LEFT_FINGER,
        },
    )
    released_peak = RewTerm(
        func=omni_mdp.released_near_target,
        weight=R["released_peak"],
        params={
            "command_name": "ee_pose",
            "scale": cfg.PLACE_RING_INNER,
            "asset_cfg": ARM,
            "grasp_offset": GRASP_OFFSET,
            "free_distance": cfg.PLACE_CUBE_FREE_DISTANCE,
            **GRIPPER_ARGS,
        },
    )
    moving_after_release = RewTerm(
        func=omni_mdp.moving_after_release,
        weight=R["moving_after_release"],
        params={
            "speed": cfg.PLACE_MOVING_SPEED,
            "asset_cfg": ARM,
            "joint_cfg": ARM_JOINTS,
            "grasp_offset": GRASP_OFFSET,
            "free_distance": cfg.PLACE_CUBE_FREE_DISTANCE,
            "open_value": GRIPPER_ARGS["open_value"],
            "closed_value": GRIPPER_ARGS["closed_value"],
            "finger_cfg": LEFT_FINGER,
        },
    )
    opened_early = RewTerm(
        func=omni_mdp.opened_early,
        weight=cfg.PLACE_OPENED_EARLY_START,
        params={
            "command_name": "ee_pose",
            "distance": cfg.PLACE_OPENED_FAR_DISTANCE,
            "asset_cfg": ARM,
            **GRIPPER_ARGS,
        },
    )

    # swinging around the goal costs a little, and waiting there with the cube held costs a little
    # more every step
    near_goal_speed = RewTerm(
        func=omni_mdp.speed_near_goal,
        weight=R["near_goal_speed"],
        params={
            "command_name": "ee_pose",
            "asset_cfg": ARM,
            "joint_cfg": ARM_JOINTS,
            "distance": cfg.PLACE_DWELL_DISTANCE,
            "speed": cfg.PLACE_MOVING_SPEED,
            "free_distance": cfg.PLACE_CUBE_FREE_DISTANCE,
            "grasp_offset": GRASP_OFFSET,
        },
    )
    dwell = RewTerm(
        func=omni_mdp.DwellNearTarget,
        weight=R["dwell"],
        params={
            "command_name": "ee_pose",
            "asset_cfg": ARM,
            "distance": cfg.PLACE_DWELL_DISTANCE,
            "grace": cfg.PLACE_DWELL_GRACE,
            "ramp": cfg.PLACE_DWELL_RAMP,
            "free_distance": cfg.PLACE_CUBE_FREE_DISTANCE,
            "grasp_offset": GRASP_OFFSET,
        },
    )
    cube_lifted = RewTerm(
        func=omni_mdp.cube_lifted,
        weight=R["cube_lifted"],
        params={"height": cfg.PLACE_LIFT_HEIGHT, "cube_height": cfg.PICK_CUBE_HEIGHT},
    )

    # no jitter: the gripper command does not flip back and forth
    gripper_flip = RewTerm(func=omni_mdp.gripper_flip, weight=cfg.PLACE_FLIP_START)

    # the cube is lifted, not pressed into the table or dragged along it
    cube_pressed = RewTerm(
        func=omni_mdp.cube_pressed_into_table,
        weight=R["cube_pressed"],
        params={
            "margin": cfg.PLACE_CUBE_MARGIN,
            "cube_height": cfg.PICK_CUBE_HEIGHT,
            "asset_cfg": ARM,
            "grasp_offset": GRASP_OFFSET,
            "free_distance": cfg.PLACE_CUBE_FREE_DISTANCE,
        },
    )
    cube_dragged = RewTerm(
        func=omni_mdp.cube_dragged_on_table,
        weight=R["cube_dragged"],
        params={"on_table": cfg.PLACE_CUBE_ON_TABLE, "cube_height": cfg.PICK_CUBE_HEIGHT},
    )

    # the gripper stays off the table
    table_touch = RewTerm(
        func=omni_mdp.table_touch_penalty,
        weight=R["table_touch"],
        params={"margin": cfg.PLACE_TABLE_MARGIN},
    )
    table_lost = RewTerm(
        func=mdp.is_terminated_term,
        weight=R["table_lost"],
        params={"term_keys": "table_pressed"},
    )

    # the cube let go at the goal ends the episode with a one-time bonus (a termination is
    # scaled by the
    # step time: 6000 is about +200), more than holding it there for the rest of the episode pays
    placed = RewTerm(
        func=mdp.is_terminated_term,
        weight=R["placed"],
        params={"term_keys": "cube_placed"},
    )

    action_rate = RewTerm(func=mdp.action_rate_l2, weight=-1e-4)
    action_limit = RewTerm(func=omni_mdp.action_out_of_range, weight=-1e-2)
    joint_vel = RewTerm(func=mdp.joint_vel_l2, weight=-1e-4, params={"asset_cfg": ARM_JOINTS})


@configclass
class TerminationsCfg:
    time_out = DoneTerm(func=mdp.time_out, time_out=True)
    table_pressed = DoneTerm(func=omni_mdp.table_pressed, params={"depth": cfg.PLACE_TABLE_DEPTH})
    cube_placed = DoneTerm(
        func=omni_mdp.cube_placed,
        params={
            "command_name": "ee_pose",
            "distance": cfg.PLACE_RING_INNER,
            "asset_cfg": ARM,
            "grasp_offset": GRASP_OFFSET,
            "free_distance": cfg.PLACE_CUBE_FREE_DISTANCE,
            **GRIPPER_ARGS,
        },
    )


@configclass
class CurriculumCfg(ApproachCurriculumCfg):
    # the cost for not getting nearer starts small and grows (a big one from the start stops
    # learning)
    stalled = CurrTerm(
        func=mdp.modify_reward_weight,
        params={
            "term_name": "stalled",
            "weight": R["stalled"],
            "num_steps": cfg.PLACE_STALLED_RAMP_STEPS,
        },
    )
    orientation_distance = CurrTerm(
        func=mdp.modify_reward_weight,
        params={
            "term_name": "orientation_distance",
            "weight": R["orientation_distance"],
            "num_steps": cfg.PLACE_ORIENTATION_RAMP,
        },
    )
    # opening early and flipping the gripper start as a small cost and grow to the final one
    opened_early = CurrTerm(
        func=mdp.modify_reward_weight,
        params={
            "term_name": "opened_early",
            "weight": R["opened_early"],
            "num_steps": cfg.PLACE_PENALTY_RAMP,
        },
    )
    gripper_flip = CurrTerm(
        func=mdp.modify_reward_weight,
        params={
            "term_name": "gripper_flip",
            "weight": R["gripper_flip"],
            "num_steps": cfg.PLACE_PENALTY_RAMP,
        },
    )


@configclass
class OmniarmPlaceEnvCfg(OmniarmApproachEnvCfg):
    scene: PlaceSceneCfg = PlaceSceneCfg(num_envs=4096, env_spacing=cfg.ENV_SPACING)
    observations: ObservationsCfg = ObservationsCfg()
    actions: ActionsCfg = ActionsCfg()
    commands: CommandsCfg = CommandsCfg()
    rewards: RewardsCfg = RewardsCfg()
    terminations: TerminationsCfg = TerminationsCfg()
    events: EventCfg = EventCfg()
    curriculum: CurriculumCfg = CurriculumCfg()

    def __post_init__(self):
        super().__post_init__()
        self.episode_length_s = cfg.PLACE_EPISODE_LENGTH
        # the real table (25 x 23 cm, front edge 1 cm in front of the base)
        length, width = cfg.PICK_TABLE_SIZE
        table = self.scene.table
        table.spawn = replace(table.spawn, size=(length, width, table.spawn.size[2]))
        table.init_state = replace(
            table.init_state,
            pos=(BASE_FRONT_X + TABLE_GAP + length / 2, 0.0, table.init_state.pos[2]),
        )
