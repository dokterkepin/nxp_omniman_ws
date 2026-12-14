"""The scene shared by the approach and pick tasks: the real table in front of the mobile base,
the cube, the arm, and the physics settings.

All positions are in the base_link frame. base_link is 0.09 m above the floor.
"""

import isaaclab.sim as sim_utils
from isaaclab.actuators import ImplicitActuatorCfg
from isaaclab.assets import ArticulationCfg, AssetBaseCfg, RigidObjectCfg
from isaaclab.scene import InteractiveSceneCfg
from isaaclab.utils import configclass, replace

from isaaclab_newton.physics import (
    MJWarpSolverCfg,
    NewtonCfg,
    NewtonCollisionPipelineCfg,
    NewtonShapeCfg,
)

from isaaclab_tasks.utils import PresetCfg

from omniman_rl.assets import OMNIARM_CFG, OMNIARM_FINGER_JOINTS

FLOOR_Z = -0.09
BASE_BOTTOM_Z = -0.0775  # bottom of the mobile base body (Base_link mesh), not the wheels
BASE_FRONT_X = 0.127  # front edge of the mobile base
TABLE_TOP_Z = BASE_BOTTOM_Z + 0.215  # measured on the real table: 21.5 cm above the base bottom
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
GRASP_OFFSET = 0.02  # finger pads are centred 2 cm beyond ee_link along its z axis

# gripper about 10 cm above the cube, tilted ~55 deg down, fingers open. Solved with the arm
# forward kinematics: the table top is level with the shoulder, so the arm cannot point straight
# down this high, and with the +-0.15 rad start noise the fingers never start in the cube.
HOME_JOINT_POS = {
    "shoulder_yaw_joint": 0.0,
    "upper_shoulder_pitch_joint": 0.20,
    "arm_yaw_joint": 0.0,
    "forearm_pitch_joint": -0.90,
    "wrist_pitch_joint": 1.50,
    "palm_yaw_joint": 0.0,
    "gripper_prismatic_joint": 0.019,
    "right_finger_prismatic_joint": -0.019,
}


##
# Physics
##


@configclass
class TablePhysicsCfg(PresetCfg):
    """Physics settings, with an elliptic friction cone and a high impratio.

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
class TableSceneCfg(InteractiveSceneCfg):
    robot: ArticulationCfg = replace(
        OMNIARM_CFG,
        prim_path="{ENV_REGEX_NS}/Robot",
        init_state=ArticulationCfg.InitialStateCfg(joint_pos=HOME_JOINT_POS),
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
