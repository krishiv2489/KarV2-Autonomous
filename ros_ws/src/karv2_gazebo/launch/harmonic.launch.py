from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
import xacro

from karv2_base.config_loader import load_and_validate_robot_profile
from karv2_base.wheels import WHEEL_ORDER
from karv2_gazebo.isolation import check_isolation
from karv2_gazebo.model import command_topic, instrument


def generate_launch_description():
    check_isolation()
    desc = Path(get_package_share_directory("karv2_description"))
    world = Path(get_package_share_directory("karv2_gazebo")) / "worlds/bench.sdf"
    profile = desc / "config/robot_profile.yaml"
    config, _ = load_and_validate_robot_profile(profile, simulated=True)
    xml = xacro.process_file(str(desc / "urdf/karv2.urdf.xacro"),
                             mappings={"robot_profile": str(profile)}).toxml()
    description = instrument(xml, config["sensors"])
    sim = Path(get_package_share_directory("ros_gz_sim")) / "launch/gz_sim.launch.py"
    bridge = [
        "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock",
        "/karv2/gz/joints@sensor_msgs/msg/JointState[gz.msgs.Model",
        "/karv2/gz/imu@sensor_msgs/msg/Imu[gz.msgs.IMU",
        "/karv2/gz/lidar@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan",
    ] + [command_topic(w) + "@std_msgs/msg/Float64]gz.msgs.Double" for w in WHEEL_ORDER]
    common = {"robot_profile": str(profile), "use_sim_time": True}
    return LaunchDescription([
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(sim)),
            launch_arguments={"gz_args": f"-s -r --headless-rendering -v 3 {world}",
                              "on_exit_shutdown": "true"}.items()),
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[{"robot_description": description, "use_sim_time": True}],
             output="screen", on_exit=Shutdown()),
        Node(package="ros_gz_sim", executable="create",
             arguments=["-world", "bench", "-name", "karv2", "-topic", "/robot_description", "-z", "0.005"],
             output="screen"),
        Node(package="ros_gz_bridge", executable="parameter_bridge", arguments=bridge,
             output="screen", on_exit=Shutdown()),
        Node(package="karv2_gazebo", executable="gazebo_mcu", parameters=[dict(common, laser_frame_id=config["sensors"]["lidar"]["frame_id"])],
             output="screen", on_exit=Shutdown()),
        Node(package="karv2_base", executable="karv2_base_node",
             parameters=[dict(common, sim_mode=True, publish_odom_tf=True,
                              imu_frame_id=config["sensors"]["imu"]["frame_id"])],
             output="screen", on_exit=Shutdown()),
    ])
