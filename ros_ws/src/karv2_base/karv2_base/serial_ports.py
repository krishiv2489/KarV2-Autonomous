"""Serial device identity checks. Only read filesystem metadata."""

import os
import stat


def same_device(first, second):
    a, b = os.stat(first), os.stat(second)
    return os.path.samestat(a, b) or (
        stat.S_ISCHR(a.st_mode) and stat.S_ISCHR(b.st_mode) and a.st_rdev == b.st_rdev
    )


def validate_ports(mode, mcu, lidar, launch_lidar):
    if mode == "sim" or not launch_lidar:
        return
    if same_device(mcu, lidar):
        raise ValueError("ESP32 and LiDAR resolve to the same device")
