"""Pick and place: the lift policy picks the cube and carries it to the place spot chosen with the
joystick marker, then the gripper opens and the reach policy moves the gripper up.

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
    lift = os.path.join(share, "models", "lift_policy.npz")
    reach = os.path.join(share, "models", "reach_policy.npz")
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
                name="lift_policy",
                output="screen",
                parameters=[
                    os.path.join(share, "config", "lift.yaml"),
                    {"policy_path": lift, "velocity_scale": scale},
                ],
            ),
            Node(
                package="omniman_rl_inference",
                executable="policy_node",
                name="reach_policy",
                output="screen",
                parameters=[
                    os.path.join(share, "config", "reach.yaml"),
                    {"policy_path": reach, "velocity_scale": scale},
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
                executable="pick_place_node",
                name="pick_place",
                output="screen",
                parameters=[
                    os.path.join(share, "config", "pick_place.yaml"),
                    {"lift_policy_path": lift, "reach_policy_path": reach},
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
                        "policy_path": lift,
                        "target_topic": "/pick_place/place",
                        "enable_service": "/pick_place/enable",
                        "redetect_service": "/aruco_object/redetect",
                    },
                ],
                condition=IfCondition(LaunchConfiguration("use_joystick")),
            ),
        ]
    )
