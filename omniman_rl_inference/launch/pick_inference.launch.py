"""Pick policy (full RL): reads the cube once from its ArUco marker, reaches it and closes the
gripper on it. The cube is 4 cm on a 1 cm plate, 5 cm to the marker (set marker_to_center
in config/aruco_object.yaml).
Choose the model with policy:=v1 (default), v2, v3 ... (models/pick_policy_<name>.npz).
Joystick: A = start, B = stop, X = look again (start joy_linux yourself).
The marker id and marker_to_center are set in config/aruco_object.yaml.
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
    # models/pick_policy_<name>.npz, chosen with policy:=v1, v2, v3 ...
    policy = ParameterValue(
        [os.path.join(share, "models", "pick_policy_"), LaunchConfiguration("policy"), ".npz"],
        value_type=str,
    )
    return LaunchDescription(
        [
            DeclareLaunchArgument("policy", default_value="v1", description="v1, v2, v3 ..."),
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
                parameters=[os.path.join(share, "config", "aruco_object.yaml")],
            ),
            Node(
                package="omniman_rl_inference",
                executable="joystick_node",
                name="joystick",
                output="screen",
                parameters=[
                    os.path.join(share, "config", "joystick.yaml"),
                    {
                        "enable_service": "/pick_policy/enable",
                        "redetect_service": "/aruco_object/redetect",
                    },
                ],
                condition=IfCondition(LaunchConfiguration("use_joystick")),
            ),
        ]
    )
