"""Pick policy (full RL): reads the cube once from its ArUco marker, reaches it and closes the
gripper on it. The cube is 4 cm on a 1 cm plate, 5 cm to the marker (aruco cube_size).
Joystick: A = start, B = stop, X = look again.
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
    policy = os.path.join(share, "models", "pick_policy.npz")
    return LaunchDescription(
        [
            DeclareLaunchArgument("velocity_scale", default_value="1.0"),
            DeclareLaunchArgument(
                "use_joystick",
                default_value="true",
                description="A starts, B stops, X looks for the cube again (needs joy_linux)",
            ),
            DeclareLaunchArgument("marker_id", default_value="0"),
            DeclareLaunchArgument(
                "cube_size",
                default_value="0.05",
                description="m, marker height above the table: the 4 cm cube on its plate",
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
                parameters=[
                    os.path.join(share, "config", "aruco_object.yaml"),
                    {
                        "object_topic": "/pick_policy/object",
                        # the pick policy was trained with the cube read once and fixed:
                        # never let the node move the cube with the gripper (an empty range
                        # switches that off)
                        "holding_min": 1.0,
                        "holding_max": 1.0,
                        "marker_id": ParameterValue(
                            LaunchConfiguration("marker_id"), value_type=int
                        ),
                        "cube_size": ParameterValue(
                            LaunchConfiguration("cube_size"), value_type=float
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
                        "target_topic": "/pick_policy/unused",
                        "enable_service": "/pick_policy/enable",
                        "redetect_service": "/aruco_object/redetect",
                    },
                ],
                condition=IfCondition(LaunchConfiguration("use_joystick")),
            ),
        ]
    )
