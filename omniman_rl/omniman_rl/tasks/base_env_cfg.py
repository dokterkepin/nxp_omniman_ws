"""The parts pick and place share: the robot and table scene, the resets, the curriculum, the
simulation and the viewer. Each task adds its own commands, actions, observations, rewards and
terminations on top. All positions are in the base_link frame.
"""

import isaaclab.envs.mdp as mdp
from isaaclab.actuators import ImplicitActuatorCfg
from isaaclab.assets import ArticulationCfg
from isaaclab.cloner.clone_plan import grid_transforms
from isaaclab.envs import ManagerBasedRLEnvCfg
from isaaclab.managers import CurriculumTermCfg as CurrTerm
from isaaclab.managers import EventTermCfg as EventTerm
from isaaclab.managers import SceneEntityCfg
from isaaclab.utils import configclass, replace
from isaaclab.visualizers import TrackingCameraCfg, VisualizerCfg

from omniman_rl.assets import OMNIARM_ARM_JOINTS, OMNIARM_CFG, OMNIARM_FINGER_JOINTS
from omniman_rl.tasks import settings as cfg
from omniman_rl.tasks.settings import CUBE_X, CUBE_Y, HOME_JOINT_POS, TABLE_HEIGHT_RANDOM
from omniman_rl.tasks.scene import TablePhysicsCfg, TableSceneCfg

SPAWN_X = (0.17 + 0.44) / 2  # where TableSceneCfg puts the cube before the reset moves it


@configclass
class BaseSceneCfg(TableSceneCfg):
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
class OmniarmBaseEnvCfg(ManagerBasedRLEnvCfg):
    def __post_init__(self):
        self.decimation = 4  # 30 Hz control
        self.episode_length_s = cfg.EPISODE_LENGTH
        self.sim.dt = 1 / 120
        # with --viz the viewer draws only a few arms, every third control step, so it stays light
        self.sim.render_interval = self.decimation * cfg.RENDER_EVERY
        self.sim.physics = TablePhysicsCfg()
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
