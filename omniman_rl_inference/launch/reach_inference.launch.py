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
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "dry_run",
                default_value="true",
                description="true = do not send commands to the arm",
            ),
            DeclareLaunchArgument("velocity_scale", default_value="1.0"),
            DeclareLaunchArgument(
                "policy_path", default_value=os.path.join(share, "models", "reach_policy.npz")
            ),
            DeclareLaunchArgument(
                "use_aruco",
                default_value="true",
                description="turn an ArUco marker into the target",
            ),
            DeclareLaunchArgument("marker_id", default_value="0"),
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
            Node(
                package="omniman_rl_inference",
                executable="reach_node",
                name="reach_policy",
                output="screen",
                parameters=[
                    os.path.join(share, "config", "reach.yaml"),
                    {
                        "policy_path": LaunchConfiguration("policy_path"),
                        "dry_run": LaunchConfiguration("dry_run"),
                        "velocity_scale": LaunchConfiguration("velocity_scale"),
                    },
                ],
            ),
        ]
    )
