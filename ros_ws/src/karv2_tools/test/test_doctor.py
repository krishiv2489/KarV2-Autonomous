"""Read-only commissioning regressions. No ROS graph or device access required."""

import json
from pathlib import Path
import subprocess
from types import SimpleNamespace

import pytest

from karv2_base.serial_ports import validate_ports
from karv2_tools.doctor import display, inventory, live_observations


ROOT = Path(__file__).resolve().parents[4]


def test_unbuilt_checkout_json(tmp_path):
    result = subprocess.run(
        ["bash", str(ROOT / "scripts/doctor.sh"), "--offline", "--json"],
        cwd=tmp_path, capture_output=True, text=True, timeout=15, check=True,
    )
    report = json.loads(result.stdout)
    assert report["offline"] is True
    assert "ros_live" not in report["checks"]
    assert report["checks"]["robot_profile"]["ok"]
    assert not report["checks"]["mission_profile_live_ready"]["ok"]


def test_serial_aliases_and_missing_devices(tmp_path, capsys):
    def report():
        return inventory(ROOT, ROOT / "config/robot_profile.yaml",
                         ROOT / "config/mission_igvc_draft.yaml", dev=tmp_path)

    mcu, lidar = tmp_path / "karv2_esp32", tmp_path / "karv2_rplidar"
    assert report()["checks"]["serial_devices"]["identity"] == "UNKNOWN"
    validate_ports("sim", mcu, lidar, True)
    validate_ports("bench", mcu, lidar, False)
    mcu.touch()
    lidar.symlink_to(mcu)
    with pytest.raises(ValueError, match="same device"):
        validate_ports("mapping", mcu, lidar, True)
    assert display(report(), True) == 1
    assert json.loads(capsys.readouterr().out)["checks"]["serial_devices"]["identity"] == "CONFLICT"
    lidar.unlink()
    lidar.touch()
    validate_ports("mapping", mcu, lidar, True)
    assert report()["checks"]["serial_devices"]["identity"] == "DISTINCT"


def test_malformed_mission_fails_inventory(tmp_path, capsys):
    mission = tmp_path / "bad.yaml"
    mission.write_text("metadata: [")
    report = inventory(ROOT, ROOT / "config/robot_profile.yaml", mission, dev=tmp_path)
    assert display(report, True) == 1
    assert "error" in json.loads(capsys.readouterr().out)["checks"]["mission_profile_live_ready"]


@pytest.mark.parametrize("age", [0, None, -1, float("nan"), 1.5, 2.0])
def test_freshness_is_bounded(age):
    result = live_observations(dict(
        mcu_status=SimpleNamespace(state=1, ppr_calibrated=False, fault_flags=0),
        sup_status=SimpleNamespace(tf_ready=True), scan=object(),
        mcu_age_s=age, sup_age_s=age, scan_age_s=age,
    ))
    recent = age in (0, 1.5)
    assert result["mcu_online"] == result["supervisor_online"] == recent
    assert result["scan_online"] == (age == 0)
    assert result["tf_ready"] is (True if recent else None)
    assert result["mcu_state"] == (1 if recent else None)


def test_shell_rejects_same_device_before_launch(tmp_path):
    port = tmp_path / "port"
    port.touch()
    alias = tmp_path / "alias"
    alias.symlink_to(port)
    # No ROS or device process is invoked. Both paths point to one temporary file.
    result = subprocess.run(
        ["bash", str(ROOT / "scripts/bringup.sh"), "--mcu-port", str(port), "--lidar-port", str(alias)],
        capture_output=True, text=True, timeout=5,
    )
    assert result.returncode == 1
    assert "same device" in result.stderr
