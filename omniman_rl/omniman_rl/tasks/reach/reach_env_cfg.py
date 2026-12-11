"""Reach task for the Omniman arm: move ee_link to a random target position.

Built on Isaac Lab's generic ReachEnvCfg. Only position is rewarded for now,
orientation is not part of the goal.
"""

from isaaclab.managers import SceneEntityCfg
from isaaclab.utils import configclass, replace

from isaaclab_tasks.core.reach.reach_env_cfg import ReachEnvCfg

from omniman_rl.assets import OMNIARM_ARM_JOINTS, OMNIARM_CFG
from omniman_rl.mdp import IntegratedJointPositionActionCfg

# base_link sits 0.09 m above the floor (base_footprint_joint in the full URDF)
_FLOOR_Z = -0.09


@configclass
class OmniarmReachEnvCfg(ReachEnvCfg):
    """Omniman arm reach, joint position control, position goal only."""

    def __post_init__(self):
        super().__post_init__()

        # robot: base is fixed, no table needed because the base is the table
        self.scene.robot = replace(OMNIARM_CFG, prim_path="{ENV_REGEX_NS}/Robot")
        self.scene.table = None
        self.scene.ground.init_state.pos = (0.0, 0.0, _FLOOR_Z)

        # actions: only the 6 arm joints, the gripper stays held by its drive
        # speed limited to the 1 rad/s of the URDF, since the simulator does not enforce it
        self.actions.arm_action = IntegratedJointPositionActionCfg(
            asset_name="robot", joint_names=OMNIARM_ARM_JOINTS, max_velocity=1.0
        )

        # observations: arm joints only
        arm_cfg = SceneEntityCfg("robot", joint_names=OMNIARM_ARM_JOINTS)
        self.observations.policy.joint_pos.params = {"asset_cfg": arm_cfg}
        self.observations.policy.joint_vel.params = {"asset_cfg": arm_cfg}

        # reset: small variation around the home pose
        self.events.reset_robot_joints.params["position_range"] = (0.7, 1.3)

        # target: random point in front of the arm, in the base_link frame.
        # Ranges checked against the arm forward kinematics and joint limits.
        self.commands.ee_pose.body_name = "ee_link"
        self.commands.ee_pose.position_success_threshold = 0.03
        self.commands.ee_pose.orientation_success_threshold = None
        self.commands.ee_pose.ranges.pos_x = (0.20, 0.40)
        self.commands.ee_pose.ranges.pos_y = (-0.20, 0.20)
        self.commands.ee_pose.ranges.pos_z = (0.12, 0.40)
        self.commands.ee_pose.ranges.roll = (0.0, 0.0)
        self.commands.ee_pose.ranges.pitch = (0.0, 0.0)
        self.commands.ee_pose.ranges.yaw = (0.0, 0.0)

        # rewards: position only
        self.rewards.end_effector_position_tracking.params["asset_cfg"].body_names = ["ee_link"]
        self.rewards.end_effector_orientation_tracking = None
        self.rewards.joint_vel.params["asset_cfg"].joint_names = OMNIARM_ARM_JOINTS
