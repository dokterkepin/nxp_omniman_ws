"""Reach policy: move the gripper to a target from the joystick marker or an ArUco marker.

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
    policy = LaunchConfiguration("policy_path")
    return LaunchDescription(
        [
            DeclareLaunchArgument("velocity_scale", default_value="1.0"),
            DeclareLaunchArgument(
                "policy_path", default_value=os.path.join(share, "models", "reach_policy.npz")
            ),
            DeclareLaunchArgument(
                "use_joystick",
                default_value="true",
                description="move the target with a joystick (joy_linux must already be running)",
            ),
            DeclareLaunchArgument(
                "use_aruco", default_value="false", description="an ArUco marker is the target"
            ),
            DeclareLaunchArgument("marker_id", default_value="0"),
            Node(
                package="omniman_rl_inference",
                executable="policy_node",
                name="reach_policy",
                output="screen",
                parameters=[
                    os.path.join(share, "config", "reach.yaml"),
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
                executable="target_joystick_node",
                name="target_joystick",
                output="screen",
                parameters=[
                    os.path.join(share, "config", "joystick.yaml"),
                    {
                        "policy_path": policy,
                        "target_topic": "/reach_policy/target",
                        "enable_service": "/reach_policy/enable",
                    },
                ],
                condition=IfCondition(LaunchConfiguration("use_joystick")),
            ),
            Node(
                package="omniman_rl_inference",
                executable="aruco_target_node",
                name="aruco_target",
                output="screen",
                parameters=[
                    {"marker_id": ParameterValue(LaunchConfiguration("marker_id"), value_type=int)}
                ],
                condition=IfCondition(LaunchConfiguration("use_aruco")),
            ),
        ]
    )
