"""Integrity and single-authority checks for KarV2 Jazzy bringup configs."""

from __future__ import annotations

import ast
from pathlib import Path
import yaml

BRINGUP_ROOT = Path(__file__).resolve().parents[1]
CFG = BRINGUP_ROOT / "config"


def _load(name: str) -> dict:
    return yaml.safe_load((CFG / name).read_text(encoding="utf-8"))


def test_sllidar_and_tf_authority() -> None:
    lidar = _load("sllidar_a1m8.yaml")["sllidar_node"]["ros__parameters"]
    assert lidar["serial_baudrate"] == 115200
    assert lidar["frame_id"] == "laser"
    assert lidar["angle_compensate"] is True

    ekf = _load("ekf.yaml")["ekf_filter_node"]["ros__parameters"]
    assert ekf["base_link_frame"] == "base_footprint"
    assert ekf["odom_frame"] == "odom"
    assert ekf["world_frame"] == "odom"
    assert ekf["publish_tf"] is True
    assert ekf["two_d_mode"] is True
    assert ekf["imu0_config"][5] is False
    assert ekf["imu0_config"][11] is True

    slam = _load("slam_toolbox.yaml")["slam_toolbox"]["ros__parameters"]
    assert slam["base_frame"] == "base_footprint"
    assert slam["odom_frame"] == "odom"
    assert slam["map_frame"] == "map"


def test_nav2_velocity_chain_consistency() -> None:
    nav2 = _load("nav2_params.yaml")
    ctrl = nav2["controller_server"]["ros__parameters"]
    beh = nav2["behavior_server"]["ros__parameters"]
    smoother = nav2["velocity_smoother"]["ros__parameters"]
    cm = nav2["collision_monitor"]["ros__parameters"]

    assert ctrl["enable_stamped_cmd_vel"] is False
    assert ctrl["speed_limit_topic"] == "/speed_limit"
    assert beh["enable_stamped_cmd_vel"] is False
    assert smoother["enable_stamped_cmd_vel"] is False
    assert cm["enable_stamped_cmd_vel"] is False

    launch_txt = (BRINGUP_ROOT / "launch" / "karv2_bringup.launch.py").read_text(encoding="utf-8")
    assert "online_async_launch.py" in launch_txt
    assert "launch_agent" in launch_txt

    assert cm["cmd_vel_in_topic"] == "/cmd_vel_smoothed"
    assert cm["cmd_vel_out_topic"] == "/cmd_vel_safe"
    assert cm["base_frame_id"] == "base_footprint"
    assert nav2["amcl"]["ros__parameters"]["base_frame_id"] == "base_footprint"
    assert nav2["amcl"]["ros__parameters"]["set_initial_pose"] is False


def test_nav2_footprint_matches_canonical_profile() -> None:
    repo_root = BRINGUP_ROOT.parents[2]
    profile = yaml.safe_load((repo_root / "config" / "robot_profile.yaml").read_text(encoding="utf-8"))
    expected = profile["geometry"]["footprint_polygon_m"]["value"]
    nav2 = _load("nav2_params.yaml")
    local = ast.literal_eval(nav2["local_costmap"]["local_costmap"]["ros__parameters"]["footprint"])
    global_ = ast.literal_eval(nav2["global_costmap"]["global_costmap"]["ros__parameters"]["footprint"])
    assert local == expected
    assert global_ == expected


def test_ros_launch_guard_before_nodes(tmp_path, monkeypatch):
    import pytest
    import ament_index_python.packages as packages
    import runpy
    from launch import LaunchContext
    from launch.actions import OpaqueFunction
    from launch_ros.actions import Node

    # Only construct the launch description. No drivers or nodes will run.
    lookup = packages.get_package_share_directory
    monkeypatch.setattr(packages, "get_package_share_directory",
                        lambda name: str(tmp_path) if name == "slam_toolbox" else lookup(name))
    entry = runpy.run_path(str(BRINGUP_ROOT / "launch/karv2_bringup.launch.py"))
    items = entry["generate_launch_description"]().entities
    guard = next(action for action in items if isinstance(action, OpaqueFunction))
    assert items.index(guard) < next(i for i, item in enumerate(items) if isinstance(item, Node))
    ctx = LaunchContext()
    port = tmp_path / "one-port"
    port.touch()
    ctx.launch_configurations.update(mode="bench", launch_lidar="true",
                                     mcu_port=str(port), lidar_port=str(port))
    with pytest.raises(ValueError, match="same device"):
        guard.execute(ctx)
    ctx.launch_configurations["mode"] = "sim"
    guard.execute(ctx)
