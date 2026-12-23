"""Reject shared or hardware-capable launch environments before starting DDS."""
import glob
import os
import shutil


def check_isolation():
    required = dict(ROS_DOMAIN_ID="95", ROS_AUTOMATIC_DISCOVERY_RANGE="LOCALHOST",
                    GZ_PARTITION="karv2_b5", GZ_IP="127.0.0.1")
    if any(os.getenv(k) != v for k, v in required.items()) or any(
        os.getenv(k) for k in ("ROS_STATIC_PEERS", "ROS_DISCOVERY_SERVER", "CYCLONEDDS_URI",
                                "FASTDDS_DEFAULT_PROFILES_FILE", "FASTRTPS_DEFAULT_PROFILES_FILE")
    ):
        raise RuntimeError("Use the B5 isolated environment described in docs/GAZEBO.md")
    for pattern in ("ttyUSB*", "ttyACM*", "ttyS*", "ttyAMA*", "serial*", "karv2*", "bus/usb"):
        if glob.glob("/dev/" + pattern):
            raise RuntimeError("Run in a container without serial or USB devices")
    if shutil.which("MicroXRCEAgent"):
        raise RuntimeError("Hardware agent detected")
    from ament_index_python.packages import PackageNotFoundError, get_package_prefix
    try:
        get_package_prefix("micro_ros_agent")
    except PackageNotFoundError:
        return
    raise RuntimeError("Hardware agent detected")
