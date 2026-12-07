import os

import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterFile
from launch_ros.substitutions import FindPackageShare
from nav2_common.launch import RewrittenYaml


def keepout_for(map_yaml, keepout=""):
    """Keepout mask yaml for a map: explicit file, else <map>_keepout.yaml next
    to the map, else an all-free mask of the same size made on the fly."""
    if keepout:
        return keepout
    base = os.path.splitext(map_yaml)[0]
    if os.path.exists(base + "_keepout.yaml"):
        return base + "_keepout.yaml"
    with open(map_yaml) as f:
        meta = yaml.safe_load(f)
    image = meta["image"]
    if not os.path.isabs(image):
        image = os.path.join(os.path.dirname(map_yaml), image)
    with open(image, "rb") as f:
        tokens = []
        while len(tokens) < 4:  # P5 width height maxval, '#' comments allowed
            line = f.readline().split(b"#")[0].split()
            tokens += line
    width, height = int(tokens[1]), int(tokens[2])
    out_dir = "/tmp/omniman_keepout"
    os.makedirs(out_dir, exist_ok=True)
    name = os.path.basename(base) + "_keepout"
    with open(os.path.join(out_dir, name + ".pgm"), "wb") as f:
        f.write(b"P5\n%d %d\n255\n" % (width, height) + b"\xfe" * (width * height))
    meta.update({"image": name + ".pgm", "mode": "trinary", "negate": 0})
    out_yaml = os.path.join(out_dir, name + ".yaml")
    with open(out_yaml, "w") as f:
        yaml.safe_dump(meta, f)
    return out_yaml


def generate_launch_description():
    pkg_path = FindPackageShare("omniman_navigation")
    nav2_bringup = FindPackageShare("nav2_bringup")

    map_file = DeclareLaunchArgument(
        "map",
        default_value=PathJoinSubstitution(
            [pkg_path, "maps", "A4F.yaml"]
        ),
        description="Full path to the map yaml file",
    )

    nav2_params_file = DeclareLaunchArgument(
        "params_file",
        default_value=PathJoinSubstitution(
            [pkg_path, "config", "nav2_params.yaml"]
        ),
        description="Full path to the Nav2 params file",
    )

    params_file = LaunchConfiguration("params_file")

    configured_params = ParameterFile(
        RewrittenYaml(
            source_file=params_file,
            root_key="",
            param_rewrites={
                "use_sim_time": "false",
                "autostart": "true",
                "yaml_filename": LaunchConfiguration("map"),
            },
            convert_types=True,
        ),
        allow_substs=True,
    )

    remappings = [("/tf", "tf"), ("/tf_static", "tf_static")]

    # --- Keepout filter ---
    #
    # filter_mask_server serves maps/keepout_mask.yaml (black = do not enter) on
    # /keepout_filter_mask, and costmap_filter_info_server tells the KeepoutFilter
    # plugins in both costmaps where to find it. Both are lifecycle nodes, hence
    # their own manager below.

    keepout_arg = DeclareLaunchArgument(
        "keepout",
        default_value="",
        description="Keepout mask yaml. Empty: <map>_keepout.yaml if it exists, "
                    "else an all-free mask is made for the map",
    )
    rviz_arg = DeclareLaunchArgument(
        "rviz", default_value="false",
        description="Start RViz on this machine (the robot has no screen)",
    )

    def filter_mask_nodes(context):
        mask = keepout_for(LaunchConfiguration("map").perform(context),
                           LaunchConfiguration("keepout").perform(context))
        print(f"[nav2_launch] keepout mask: {mask}")
        return [Node(
            package="nav2_map_server",
            executable="map_server",
            name="filter_mask_server",
            output="screen",
            parameters=[configured_params, {"yaml_filename": mask}],
            remappings=remappings,
        )]

    costmap_filter_info_server = Node(
        package="nav2_map_server",
        executable="costmap_filter_info_server",
        name="costmap_filter_info_server",
        output="screen",
        parameters=[configured_params],
        remappings=remappings,
    )

    lifecycle_manager_filters = Node(
        package="nav2_lifecycle_manager",
        executable="lifecycle_manager",
        name="lifecycle_manager_filters",
        output="screen",
        parameters=[{
            "use_sim_time": False,
            "autostart": True,
            "node_names": ["filter_mask_server", "costmap_filter_info_server"],
        }],
    )

    # --- Localization (map_server + amcl) ---

    localization_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [nav2_bringup, "launch", "localization_launch.py"]
            )
        ),
        launch_arguments={
            "map": LaunchConfiguration("map"),
            "params_file": params_file,
            "use_sim_time": "false",
            "autostart": "true",
        }.items(),
    )

    # controller_server publishes /cmd_vel directly - nothing sits between it
    # and the robot.
    #
    #   controller_server --> /cmd_vel --> twist_to_twist_stamped
    #                                  --> /cmd_vel_stamped --> mecanum controller
    #
    # NOTE: with no velocity_smoother, NOTHING in the stack limits acceleration.
    # Humble's MPPI has no acceleration constraints (ControlConstraints is
    # {vx_max, vx_min, vy, wz} only) and mecanum_drive_controller implements no
    # limits either (unlike diff_drive_controller, which has
    # has_acceleration_limits / max_acceleration / max_jerk). So a commanded
    # step from 0 to vx_max reaches the wheels in one 50 ms control tick.
    controller_server = Node(
        package="nav2_controller",
        executable="controller_server",
        output="screen",
        parameters=[configured_params],
        remappings=remappings,
    )

    planner_server = Node(
        package="nav2_planner",
        executable="planner_server",
        name="planner_server",
        output="screen",
        parameters=[configured_params],
        remappings=remappings,
    )

    behavior_server = Node(
        package="nav2_behaviors",
        executable="behavior_server",
        name="behavior_server",
        output="screen",
        parameters=[configured_params],
        remappings=remappings,
    )

    # Provides /navigate_to_pose, which BasicNavigator (nav2_simple_commander)
    # connects to. Uses config/navigate_to_pose_recover.xml: Nav2's stock tree
    # with 2 Hz replanning and, when stuck, an immediate back-up instead of a
    # spin; it keeps retrying instead of giving up after 6 recoveries.
    bt_navigator = Node(
        package="nav2_bt_navigator",
        executable="bt_navigator",
        name="bt_navigator",
        output="screen",
        parameters=[configured_params, {
            "default_nav_to_pose_bt_xml": PathJoinSubstitution(
                [pkg_path, "config", "navigate_to_pose_recover.xml"]),
        }],
        remappings=remappings,
    )

    # node_names must list exactly the lifecycle nodes that are actually running.
    # Naming one that was never launched leaves the manager waiting on it forever
    # and the stack never reaches active.
    lifecycle_manager = Node(
        package="nav2_lifecycle_manager",
        executable="lifecycle_manager",
        name="lifecycle_manager_navigation",
        output="screen",
        parameters=[{
            "use_sim_time": False,
            "autostart": True,
            "node_names": [
                "bt_navigator",
                "controller_server",
                "planner_server",
                "behavior_server",
            ],
        }],
    )

    # --- Twist → TwistStamped relay for mecanum controller ---

    twist_relay = Node(
        package="omniman_ros2_control",
        executable="twist_to_twist_stamped.py",
        name="twist_to_twist_stamped",
        output="screen",
    )

    rviz_config = PathJoinSubstitution(
        [pkg_path, "config", "nav2_config.rviz"]
    )

    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="screen",
        arguments=["-d", rviz_config],
        condition=IfCondition(LaunchConfiguration("rviz")),
    )

    web_ui_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [FindPackageShare("omniman_navigation"), "launch", "web_ui_launch.py"]
            )
        ),
    )

    return LaunchDescription([
        map_file,
        nav2_params_file,
        keepout_arg,
        rviz_arg,
        localization_launch,
        OpaqueFunction(function=filter_mask_nodes),
        costmap_filter_info_server,
        lifecycle_manager_filters,
        controller_server,
        planner_server,
        behavior_server,
        bt_navigator,
        lifecycle_manager,
        twist_relay,
        rviz_node,
        web_ui_launch,
    ])
