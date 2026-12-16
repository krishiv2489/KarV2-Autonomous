from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description() -> LaunchDescription:
    desc_share = Path(get_package_share_directory("karv2_description"))
    default_xacro = str(desc_share / "urdf" / "karv2.urdf.xacro")
    default_profile = str(desc_share / "config" / "robot_profile.yaml")

    robot_profile_arg = DeclareLaunchArgument("robot_profile", default_value=default_profile)
    robot_desc = ParameterValue(
        Command(["xacro ", default_xacro, " robot_profile:=", LaunchConfiguration("robot_profile")]),
        value_type=str,
    )

    rsp = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="screen",
        parameters=[{"robot_description": robot_desc, "use_sim_time": False}],
    )
    return LaunchDescription([robot_profile_arg, rsp])
