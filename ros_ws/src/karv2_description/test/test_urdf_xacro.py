"""Validate KarV2 URDF/Xacro expansion and canonical REP-103 TF chain."""

from __future__ import annotations

import math
import subprocess
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest


PKG_ROOT = Path(__file__).resolve().parents[1]
REPO_ROOT = Path(__file__).resolve().parents[4]
XACRO_PATH = PKG_ROOT / "urdf" / "karv2.urdf.xacro"
PROFILE_YAML = REPO_ROOT / "config" / "robot_profile.yaml"


def _expand_xacro(**overrides: str) -> ET.Element:
    cmd = ["xacro", str(XACRO_PATH), f"robot_profile:={PROFILE_YAML}"]
    for key, val in overrides.items():
        cmd.append(f"{key}:={val}")
    xml_text = subprocess.check_output(cmd, text=True)
    return ET.fromstring(xml_text)


def test_urdf_tf_chain_and_wheels() -> None:
    root = _expand_xacro()
    assert root.tag == "robot"
    assert root.attrib["name"] == "karv2"

    links = {el.attrib["name"]: el for el in root.findall("link")}
    joints = {el.attrib["name"]: el for el in root.findall("joint")}

    for expected in (
        "base_footprint",
        "base_link",
        "chassis_link",
        "front_left_wheel_link",
        "front_right_wheel_link",
        "rear_left_wheel_link",
        "rear_right_wheel_link",
        "imu_link",
        "laser_mount_link",
        "laser",
    ):
        assert expected in links

    assert joints["base_link_joint"].find("parent").attrib["link"] == "base_footprint"
    assert joints["base_link_joint"].find("child").attrib["link"] == "base_link"
    bl_xyz = tuple(float(v) for v in joints["base_link_joint"].find("origin").attrib["xyz"].split())
    assert bl_xyz == pytest.approx((0.0, 0.0, 0.035), abs=1e-6)

    assert joints["imu_joint"].find("parent").attrib["link"] == "base_link"
    assert joints["imu_joint"].find("child").attrib["link"] == "imu_link"
    assert joints["laser_mount_joint"].find("parent").attrib["link"] == "base_link"
    assert joints["laser_mount_joint"].find("child").attrib["link"] == "laser_mount_link"
    assert joints["laser_optical_joint"].find("parent").attrib["link"] == "laser_mount_link"
    assert joints["laser_optical_joint"].find("child").attrib["link"] == "laser"

    fl_xyz = tuple(float(v) for v in joints["front_left_wheel_joint"].find("origin").attrib["xyz"].split())
    assert fl_xyz == pytest.approx((0.11, 0.155, 0.0), abs=1e-6)
    axis = tuple(float(v) for v in joints["front_left_wheel_joint"].find("axis").attrib["xyz"].split())
    assert axis == pytest.approx((0.0, 1.0, 0.0), abs=1e-6)


def test_urdf_calibration_overrides() -> None:
    calibrated = _expand_xacro(wheel_diameter_m="0.072", wheelbase_m="0.310", track_width_m="0.295")
    joints = {el.attrib["name"]: el for el in calibrated.findall("joint")}
    bl_xyz = tuple(float(v) for v in joints["base_link_joint"].find("origin").attrib["xyz"].split())
    assert bl_xyz == pytest.approx((0.0, 0.0, 0.036), abs=1e-6)
    rr_xyz = tuple(float(v) for v in joints["rear_right_wheel_joint"].find("origin").attrib["xyz"].split())
    assert rr_xyz == pytest.approx((-0.155, -0.1475, 0.0), abs=1e-6)
    assert math.isfinite(rr_xyz[0])
