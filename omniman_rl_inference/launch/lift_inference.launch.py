"""Lift policy: grasp the cube with the ArUco marker on top and carry it to the joystick marker.

Start joy_linux yourself when using the joystick.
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
    policy = os.path.join(share, "models", "lift_policy.npz")
    return LaunchDescription(
        [
            DeclareLaunchArgument("velocity_scale", default_value="1.0"),
            DeclareLaunchArgument(
                "use_joystick",
                default_value="true",
                description="move the goal with a joystick (joy_linux must already be running)",
            ),
            DeclareLaunchArgument("marker_id", default_value="0"),
            Node(
                package="omniman_rl_inference",
                executable="policy_node",
                name="lift_policy",
                output="screen",
                parameters=[
                    os.path.join(share, "config", "lift.yaml"),
                    {
                        "policy_path": policy,
                        "velocity_scale": ParameterValue(
                            LaunchConfiguration("velocity_scale"), value_type=float
                        ),
                    },
                ],
            ),
            Node(
                package="omniman_rl_inference",
                executable="aruco_object_node",
                name="aruco_object",
                output="screen",
                parameters=[
                    os.path.join(share, "config", "aruco_object.yaml"),
                    {
                        "marker_id": ParameterValue(
                            LaunchConfiguration("marker_id"), value_type=int
                        )
                    },
                ],
            ),
            Node(
                package="omniman_rl_inference",
                executable="target_joystick_node",
                name="target_joystick",
                output="screen",
                parameters=[
                    os.path.join(share, "config", "joystick.yaml"),
                    {
                        "policy_path": policy,
                        "target_topic": "/lift_policy/target",
                        "enable_service": "/lift_policy/enable",
                        "redetect_service": "/aruco_object/redetect",
                    },
                ],
                condition=IfCondition(LaunchConfiguration("use_joystick")),
            ),
        ]
    )
