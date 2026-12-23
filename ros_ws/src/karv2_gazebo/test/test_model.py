from pathlib import Path
import xml.etree.ElementTree as ET
import pytest

from karv2_gazebo.model import instrument
from karv2_base.wheels import WHEEL_JOINT_NAMES


def test_model_plugins_and_missing_joint():
    sensors = {"imu": {"frame_id": "imu_link"}, "lidar": {"frame_id": "laser", "scan_frequency_hz": 10}}
    xml = '<robot><link name="imu_link"/><link name="laser"/>' + ''.join(
        f'<joint name="{name}"/>' for name in WHEEL_JOINT_NAMES) + '</robot>'
    model = ET.fromstring(instrument(xml, sensors))
    assert {s.get("type") for s in model.iter("sensor")} == {"imu", "gpu_lidar"}
    controllers = model.findall(".//plugin[@name='gz::sim::systems::JointController']")
    assert [c.findtext("joint_name") for c in controllers] == list(WHEEL_JOINT_NAMES)
    assert len({c.findtext("topic") for c in controllers}) == 4
    with pytest.raises(ValueError):
        instrument(xml.replace(WHEEL_JOINT_NAMES[0], "missing"), sensors)
    ET.parse(Path(__file__).resolve().parents[1] / "worlds/bench.sdf")
