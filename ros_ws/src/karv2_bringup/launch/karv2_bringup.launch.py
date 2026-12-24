"""Unified KarV2 bringup across bench, mapping, localize, mission, and sim modes."""

from __future__ import annotations

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _check_ports(context):
    from karv2_base.serial_ports import validate_ports

    validate_ports(
        LaunchConfiguration("mode").perform(context),
        LaunchConfiguration("mcu_port").perform(context),
        LaunchConfiguration("lidar_port").perform(context),
        LaunchConfiguration("launch_lidar").perform(context).lower() == "true",
    )


def generate_launch_description() -> LaunchDescription:
    bringup_share = Path(get_package_share_directory("karv2_bringup"))
    desc_share = Path(get_package_share_directory("karv2_description"))

    mode_arg = DeclareLaunchArgument(
        "mode",
        default_value="bench",
        description="Operational mode: bench | mapping | localize | mission | sim",
    )
    robot_profile_arg = DeclareLaunchArgument(
        "robot_profile",
        default_value=str(desc_share / "config" / "robot_profile.yaml"),
    )
    mission_profile_arg = DeclareLaunchArgument(
        "mission_profile",
        default_value=str(bringup_share / "config" / "mission_igvc_draft.yaml"),
    )
    map_yaml_arg = DeclareLaunchArgument(
        "map_yaml",
        default_value="",
    )
    mcu_port_arg = DeclareLaunchArgument("mcu_port", default_value="/dev/karv2_esp32")
    mcu_baud_arg = DeclareLaunchArgument("mcu_baud", default_value="460800")
    lidar_port_arg = DeclareLaunchArgument("lidar_port", default_value="/dev/karv2_rplidar")
    use_rviz_arg = DeclareLaunchArgument("use_rviz", default_value="false")
    allow_sim_draft_arg = DeclareLaunchArgument("allow_sim_draft", default_value="false")
    launch_agent_arg = DeclareLaunchArgument("launch_agent", default_value="true")
    launch_lidar_arg = DeclareLaunchArgument("launch_lidar", default_value="true")
    enable_vision_arg = DeclareLaunchArgument("enable_vision", default_value="false")
    camera_topic_arg = DeclareLaunchArgument("camera_topic", default_value="/camera/image_raw")

    mode = LaunchConfiguration("mode")
    run_agent = PythonExpression(
        ["'", mode, "' != 'sim' and '", LaunchConfiguration("launch_agent"), "'.lower() == 'true'"]
    )
    run_lidar = PythonExpression(
        ["'", mode, "' != 'sim' and '", LaunchConfiguration("launch_lidar"), "'.lower() == 'true'"]
    )
    is_sim = PythonExpression(["'", mode, "' == 'sim'"])
    use_ekf = PythonExpression(["'", mode, "' in ['mapping', 'localize', 'mission', 'sim']"])
    use_mapping = PythonExpression(["'", mode, "' == 'mapping'"])
    use_nav = PythonExpression(["'", mode, "' in ['localize', 'mission', 'sim']"])
    use_mission = PythonExpression(["'", mode, "' in ['mission', 'sim']"])
    run_vision = PythonExpression(
        ["'", mode, "' in ['mission', 'sim'] and '", LaunchConfiguration("enable_vision"), "'.lower() == 'true'"]
    )
    require_scan_tf = PythonExpression(["'", mode, "' in ['mapping', 'localize', 'mission', 'sim']"])

    description_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(desc_share / "launch" / "description.launch.py")),
        launch_arguments={"robot_profile": LaunchConfiguration("robot_profile")}.items(),
    )

    # Live hardware transport & LiDAR (never started in sim mode; skipped when external systemd agent owns port)
    micro_ros_agent = Node(
        package="micro_ros_agent",
        executable="micro_ros_agent",
        name="micro_ros_agent",
        condition=IfCondition(run_agent),
        output="screen",
        arguments=[
            "serial",
            "--dev",
            LaunchConfiguration("mcu_port"),
            "-b",
            LaunchConfiguration("mcu_baud"),
        ],
    )

    sllidar_node = Node(
        package="sllidar_ros2",
        executable="sllidar_node",
        name="sllidar_node",
        condition=IfCondition(run_lidar),
        output="screen",
        parameters=[
            str(bringup_share / "config" / "sllidar_a1m8.yaml"),
            {"serial_port": LaunchConfiguration("lidar_port")},
        ],
    )

    # Deterministic virtual MCU + LiDAR for sim mode only
    sim_mcu_node = Node(
        package="karv2_base",
        executable="karv2_sim_mcu_node",
        name="karv2_sim_mcu",
        condition=IfCondition(is_sim),
        output="screen",
        parameters=[{"robot_profile": LaunchConfiguration("robot_profile"), "publish_scan": True}],
    )

    base_node = Node(
        package="karv2_base",
        executable="karv2_base_node",
        name="karv2_base",
        output="screen",
        parameters=[
            {
                "robot_profile": LaunchConfiguration("robot_profile"),
                "sim_mode": ParameterValue(is_sim, value_type=bool),
                "publish_odom_tf": False,
                "require_scan": ParameterValue(require_scan_tf, value_type=bool),
                "require_tf": ParameterValue(require_scan_tf, value_type=bool),
            }
        ],
    )

    ekf_node = Node(
        package="robot_localization",
        executable="ekf_node",
        name="ekf_filter_node",
        condition=IfCondition(use_ekf),
        output="screen",
        parameters=[str(bringup_share / "config" / "ekf.yaml")],
    )

    slam_share = Path(get_package_share_directory("slam_toolbox"))
    slam_node = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(slam_share / "launch" / "online_async_launch.py")),
        condition=IfCondition(use_mapping),
        launch_arguments={
            "autostart": "true",
            "use_lifecycle_manager": "false",
            "use_sim_time": "false",
            "slam_params_file": str(bringup_share / "config" / "slam_toolbox.yaml"),
        }.items(),
    )

    nav2_params = str(bringup_share / "config" / "nav2_params.yaml")
    nav_remaps = [("/tf", "tf"), ("/tf_static", "tf_static")]

    effective_map_yaml = PythonExpression([
        "'", LaunchConfiguration("map_yaml"), "' if '", LaunchConfiguration("map_yaml"),
        "' != '' else ('", str(bringup_share / "maps" / "igvc_draft_sim.yaml"), "' if '", mode, "' == 'sim' else '')"
    ])

    map_server = Node(
        package="nav2_map_server",
        executable="map_server",
        name="map_server",
        condition=IfCondition(use_nav),
        output="screen",
        parameters=[nav2_params, {"yaml_filename": effective_map_yaml}],
        remappings=nav_remaps,
    )

    amcl = Node(
        package="nav2_amcl",
        executable="amcl",
        name="amcl",
        condition=IfCondition(use_nav),
        output="screen",
        parameters=[
            nav2_params,
            {
                "set_initial_pose": ParameterValue(is_sim, value_type=bool),
                "initial_pose": {"x": 1.5, "y": 1.5, "z": 0.0, "yaw": 0.0},
            },
        ],
        remappings=nav_remaps,
    )

    lifecycle_localization = Node(
        package="nav2_lifecycle_manager",
        executable="lifecycle_manager",
        name="lifecycle_manager_localization",
        condition=IfCondition(use_nav),
        output="screen",
        parameters=[{"autostart": True, "node_names": ["map_server", "amcl"]}],
    )

    controller_server = Node(
        package="nav2_controller",
        executable="controller_server",
        name="controller_server",
        condition=IfCondition(use_nav),
        output="screen",
        parameters=[nav2_params],
        remappings=nav_remaps + [("cmd_vel", "/cmd_vel_nav")],
    )

    smoother_server = Node(
        package="nav2_smoother",
        executable="smoother_server",
        name="smoother_server",
        condition=IfCondition(use_nav),
        output="screen",
        parameters=[nav2_params],
        remappings=nav_remaps,
    )

    planner_server = Node(
        package="nav2_planner",
        executable="planner_server",
        name="planner_server",
        condition=IfCondition(use_nav),
        output="screen",
        parameters=[nav2_params],
        remappings=nav_remaps,
    )

    behavior_server = Node(
        package="nav2_behaviors",
        executable="behavior_server",
        name="behavior_server",
        condition=IfCondition(use_nav),
        output="screen",
        parameters=[nav2_params],
        remappings=nav_remaps + [("cmd_vel", "/cmd_vel_nav")],
    )

    bt_navigator = Node(
        package="nav2_bt_navigator",
        executable="bt_navigator",
        name="bt_navigator",
        condition=IfCondition(use_nav),
        output="screen",
        parameters=[nav2_params],
        remappings=nav_remaps,
    )

    waypoint_follower = Node(
        package="nav2_waypoint_follower",
        executable="waypoint_follower",
        name="waypoint_follower",
        condition=IfCondition(use_nav),
        output="screen",
        parameters=[nav2_params],
        remappings=nav_remaps,
    )

    velocity_smoother = Node(
        package="nav2_velocity_smoother",
        executable="velocity_smoother",
        name="velocity_smoother",
        condition=IfCondition(use_nav),
        output="screen",
        parameters=[nav2_params],
        remappings=nav_remaps + [("cmd_vel", "/cmd_vel_nav")],
    )

    collision_monitor = Node(
        package="nav2_collision_monitor",
        executable="collision_monitor",
        name="collision_monitor",
        condition=IfCondition(use_nav),
        output="screen",
        parameters=[nav2_params],
        remappings=nav_remaps,
    )

    lifecycle_navigation = Node(
        package="nav2_lifecycle_manager",
        executable="lifecycle_manager",
        name="lifecycle_manager_navigation",
        condition=IfCondition(use_nav),
        output="screen",
        parameters=[
            {
                "autostart": True,
                "node_names": [
                    "controller_server",
                    "smoother_server",
                    "planner_server",
                    "behavior_server",
                    "bt_navigator",
                    "waypoint_follower",
                    "velocity_smoother",
                    "collision_monitor",
                ],
            }
        ],
    )

    # On a 4 GiB Pi 5, starting all Nav2 lifecycle nodes and the simulated/live
    # sensor graph in the same launch turn can make the lifecycle manager send
    # its first change_state request before the TF and map services are ready.
    # A short deterministic delay keeps startup fail-closed while avoiding a
    # transient service timeout during normal bringup.  The Node conditions
    # still prevent either manager from starting in bench/mapping modes.
    lifecycle_localization_start = TimerAction(
        period=2.0,
        actions=[lifecycle_localization],
    )
    lifecycle_navigation_start = TimerAction(
        period=4.0,
        actions=[lifecycle_navigation],
    )

    mission_node = Node(
        package="karv2_mission",
        executable="karv2_mission_node",
        name="karv2_mission",
        condition=IfCondition(use_mission),
        output="screen",
        parameters=[
            {
                "robot_profile": LaunchConfiguration("robot_profile"),
                "mission_profile": LaunchConfiguration("mission_profile"),
                "sim_mode": ParameterValue(is_sim, value_type=bool),
                "allow_sim_draft": ParameterValue(LaunchConfiguration("allow_sim_draft"), value_type=bool),
            }
        ],
    )

    # Create the mission ActionClient after Nav2 has had time to create and
    # activate navigate_to_pose.  The base supervisor and all safety gates
    # start immediately; this only delays mission self-check publication.
    mission_start = TimerAction(
        period=10.0,
        actions=[mission_node],
    )

    stop_sign_node = Node(
        package="karv2_mission",
        executable="karv2_stop_sign_node",
        name="karv2_stop_sign_detector",
        condition=IfCondition(run_vision),
        output="screen",
        parameters=[{"image_topic": LaunchConfiguration("camera_topic")}],
    )

    rviz = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        condition=IfCondition(LaunchConfiguration("use_rviz")),
        arguments=["-d", str(desc_share / "rviz" / "karv2_nav.rviz")],
        output="screen",
    )

    return LaunchDescription(
        [
            mode_arg,
            robot_profile_arg,
            mission_profile_arg,
            map_yaml_arg,
            mcu_port_arg,
            mcu_baud_arg,
            lidar_port_arg,
            use_rviz_arg,
            allow_sim_draft_arg,
            launch_agent_arg,
            launch_lidar_arg,
            enable_vision_arg,
            camera_topic_arg,
            OpaqueFunction(function=_check_ports),
            description_launch,
            micro_ros_agent,
            sllidar_node,
            sim_mcu_node,
            base_node,
            ekf_node,
            slam_node,
            map_server,
            amcl,
            lifecycle_localization_start,
            controller_server,
            smoother_server,
            planner_server,
            behavior_server,
            bt_navigator,
            waypoint_follower,
            velocity_smoother,
            collision_monitor,
            lifecycle_navigation_start,
            mission_start,
            stop_sign_node,
            rviz,
        ]
    )
