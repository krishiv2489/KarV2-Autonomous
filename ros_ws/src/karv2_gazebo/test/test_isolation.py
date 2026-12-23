import pytest
from karv2_gazebo import isolation


@pytest.mark.parametrize("hazard", ["domain", "discovery", "peer", "serial", "agent"])
def test_refuse_nonisolated_launch(monkeypatch, hazard):
    for key in ("ROS_STATIC_PEERS", "ROS_DISCOVERY_SERVER", "CYCLONEDDS_URI",
                "FASTDDS_DEFAULT_PROFILES_FILE", "FASTRTPS_DEFAULT_PROFILES_FILE"):
        monkeypatch.delenv(key, raising=False)
    monkeypatch.setenv("ROS_DOMAIN_ID", "0" if hazard == "domain" else "95")
    monkeypatch.setenv("ROS_AUTOMATIC_DISCOVERY_RANGE", "SUBNET" if hazard == "discovery" else "LOCALHOST")
    monkeypatch.setenv("GZ_PARTITION", "karv2_b5")
    monkeypatch.setenv("GZ_IP", "127.0.0.1")
    if hazard == "peer":
        monkeypatch.setenv("ROS_STATIC_PEERS", "example.invalid")
    monkeypatch.setattr(isolation.glob, "glob", lambda path: ["/dev/ttyUSB0"] if hazard == "serial" else [])
    monkeypatch.setattr(isolation.shutil, "which", lambda name: name if hazard == "agent" else None)
    with pytest.raises(RuntimeError, match={
        "serial": "serial", "agent": "Hardware agent"
    }.get(hazard, "isolated")):
        isolation.check_isolation()
