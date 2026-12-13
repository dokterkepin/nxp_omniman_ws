"""Pick and place in steps (home, look, pregrasp, grasp, close, lift, place, release, retreat)
with the approach policy. A: pick and place, B: stop, X: look at the cube again.
The cube is put down 10 cm ahead of where it stood (set another spot with ~/place).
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
    policy = os.path.join(share, "models", "approach_policy.npz")
    scale = ParameterValue(LaunchConfiguration("velocity_scale"), value_type=float)
    return LaunchDescription(
        [
            DeclareLaunchArgument("velocity_scale", default_value="1.0"),
            DeclareLaunchArgument(
                "use_joystick",
                default_value="true",
                description="choose the place spot with a joystick (joy_linux must be running)",
            ),
            DeclareLaunchArgument("marker_id", default_value="0"),
            Node(
                package="omniman_rl_inference",
                executable="policy_node",
                name="approach_policy",
                output="screen",
                parameters=[
                    os.path.join(share, "config", "approach.yaml"),
                    {"policy_path": policy, "velocity_scale": scale},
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
                        "object_topic": "/pick_place/object",
                        "marker_id": ParameterValue(
                            LaunchConfiguration("marker_id"), value_type=int
                        ),
                    },
                ],
            ),
            Node(
                package="omniman_rl_inference",
                executable="pick_place_node",
                name="pick_place",
                output="screen",
                parameters=[os.path.join(share, "config", "pick_place.yaml")],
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
                        "target_topic": "/pick_place/unused",
                        "enable_service": "/pick_place/enable",
                        "redetect_service": "/aruco_object/redetect",
                    },
                ],
                condition=IfCondition(LaunchConfiguration("use_joystick")),
            ),
        ]
    )
