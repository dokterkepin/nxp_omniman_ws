"""Pick and place: the pick policy, then the place policy, one run per press of A.

    A = start (look for the cube, pick it, carry it to the place target, let it go)
    B = stop (the arm holds its position)       X = look for the cube again

Models: pick_policy_v3.npz and place_policy_v2.npz (change the names below for a new version).
Where the cube goes: place_target in config/workflow.yaml.
Start joy_linux yourself. The marker id and marker_to_center are in config/aruco_object.yaml.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory("omniman_rl_inference")

    pick_model = os.path.join(share, "models", "pick_policy_v3.npz")
    place_model = os.path.join(share, "models", "place_policy_v2.npz")
    velocity_scale = ParameterValue(LaunchConfiguration("velocity_scale"), value_type=float)
    return LaunchDescription(
        [
            DeclareLaunchArgument("velocity_scale", default_value="1.0"),
            DeclareLaunchArgument(
                "use_joystick",
                default_value="true",
                description="A starts, B stops, X looks for the cube again (needs joy_linux)",
            ),
            Node(
                package="omniman_rl_inference",
                executable="policy_node",
                name="pick_policy",
                output="screen",
                parameters=[
                    os.path.join(share, "config", "pick.yaml"),
                    {"policy_path": pick_model, "velocity_scale": velocity_scale},
                ],
            ),
            Node(
                package="omniman_rl_inference",
                executable="policy_node",
                name="place_policy",
                output="screen",
                parameters=[
                    os.path.join(share, "config", "pick.yaml"),
                    {
                        "policy_path": place_model,
                        "velocity_scale": velocity_scale,
                        # it starts where the pick ended, with the cube in the gripper: no home
                        "move_to_start": False,
                    },
                ],
            ),
            Node(
                package="omniman_rl_inference",
                executable="aruco_object_node",
                name="aruco_object",
                output="screen",
                parameters=[os.path.join(share, "config", "aruco_object.yaml")],
            ),
            Node(
                package="omniman_rl_inference",
                executable="workflow_node",
                name="workflow",
                output="screen",
                parameters=[os.path.join(share, "config", "workflow.yaml")],
            ),
            Node(
                package="omniman_rl_inference",
                executable="joystick_node",
                name="joystick",
                output="screen",
                parameters=[
                    os.path.join(share, "config", "joystick.yaml"),
                    {
                        "enable_service": "/workflow/enable",
                        "redetect_service": "/aruco_object/redetect",
                    },
                ],
                condition=IfCondition(LaunchConfiguration("use_joystick")),
            ),
        ]
    )
