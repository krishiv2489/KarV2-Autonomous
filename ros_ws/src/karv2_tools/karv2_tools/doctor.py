"""Read-only checks shared by the installed CLI and an unbuilt source checkout."""

import json
import os
from pathlib import Path
import shutil
from typing import Any

from karv2_base.config_loader import load_and_validate_robot_profile, validate_mission_profile
from karv2_base.serial_ports import same_device


def inventory(root: Path, rpath: Path, mpath: Path, dev=Path("/dev")):
    report: dict[str, Any] = {
        "repo_root": str(root),
        "robot_profile": str(rpath),
        "mission_profile": str(mpath),
        "checks": {},
    }

    try:
        _, summary = load_and_validate_robot_profile(rpath)
        report["checks"]["robot_profile"] = {
            "ok": True,
            "revision": summary.revision,
            "ppr_calibrated": summary.ppr_calibrated,
            "provisional_count": len(summary.provisional_fields),
        }
    except Exception as exc:
        report["checks"]["robot_profile"] = {"ok": False, "error": str(exc)}

    try:
        _, issues = validate_mission_profile(mpath, require_approved_for_live=True)
        report["checks"]["mission_profile_live_ready"] = {"ok": len(issues) == 0, "blocking_issues": issues}
    except Exception as exc:
        report["checks"]["mission_profile_live_ready"] = {"ok": False, "error": str(exc)}

    disk = shutil.disk_usage(root)
    free_gb = disk.free / (1024 ** 3)
    report["checks"]["disk_free_gb"] = {"free_gb": round(free_gb, 2), "ok": free_gb >= 1.0}

    mcu, lidar = dev / "karv2_esp32", dev / "karv2_rplidar"
    links = [str(p) for p in (mcu, lidar) if p.exists()]
    state = "UNKNOWN"
    if len(links) == 2:
        try:
            state = "CONFLICT" if same_device(mcu, lidar) else "DISTINCT"
        except OSError:
            state = "ERROR"
    report["checks"]["serial_devices"] = {
        "karv2_symlinks": links,
        "by_id": sorted(str(p) for p in (dev / "serial/by-id").glob("*")),
        "by_path": sorted(str(p) for p in (dev / "serial/by-path").glob("*")),
        "identity": state,
    }
    return report


def live_observations(snap):
    def recent(key, seconds):
        age = snap.get(key)
        return age is not None and 0 <= age < seconds

    mcu = snap["mcu_status"] if recent("mcu_age_s", 2.0) else None
    sup = snap["sup_status"] if recent("sup_age_s", 2.0) else None
    return {
        "mcu_online": mcu is not None,
        "mcu_state": int(mcu.state) if mcu is not None else None,
        "mcu_ppr_calibrated": bool(mcu.ppr_calibrated) if mcu is not None else None,
        "mcu_fault_flags": int(mcu.fault_flags) if mcu is not None else None,
        "supervisor_online": sup is not None,
        "scan_online": snap["scan"] is not None and recent("scan_age_s", 1.5),
        "tf_ready": bool(sup.tf_ready) if sup is not None else None,
    }


def display(report, json_mode):
    checks = report["checks"]
    report["offline"] = "ros_live" not in checks
    if not json_mode:
        print("=== KarV2 Doctor Report ===")
    print(json.dumps(report, indent=2, allow_nan=False))
    # An intentionally unapproved mission is normal during offline development.
    ok = (checks["robot_profile"]["ok"] and checks["disk_free_gb"]["ok"]
          and "error" not in checks["mission_profile_live_ready"]
          and checks["serial_devices"]["identity"] not in ("CONFLICT", "ERROR"))
    return 0 if ok else 1


if __name__ == "__main__":
    import sys

    root = Path(os.environ["KARV2_REPO_ROOT"])
    report = inventory(root, root / "config/robot_profile.yaml", root / "config/mission_igvc_draft.yaml")
    sys.exit(display(report, "--json" in sys.argv[1:]))
