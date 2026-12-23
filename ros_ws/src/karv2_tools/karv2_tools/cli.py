"""Headless CLI and Textual TUI launcher for KarV2-Autonomous."""

from __future__ import annotations

import argparse
import copy
import datetime as dt
import json
import math
import os
import shutil
import signal
import subprocess
import sys
import time
from pathlib import Path
from typing import Any

from karv2_base.config_loader import (
    diff_profiles,
    load_and_validate_robot_profile,
    save_robot_profile_with_backup,
    validate_mission_profile,
)
from karv2_interfaces.msg import McuStatus, WheelCommand, WheelState
from karv2_interfaces.srv import McuConfig, McuWheelTest, MissionCommand, SupervisorArm

from .calibration_math import (
    analyze_step_response,
    compute_effective_track_from_rotation,
    compute_imu_calibration,
    compute_ppr_from_samples,
    compute_wheel_diameter_from_roll,
)

WHEEL_NAMES = ("FL", "FR", "RL", "RR")
CLI_DISCOVERY_TIMEOUT_S = 5.0
CALIBRATION_MAX_TOPIC_AGE_S = 0.5
MOTOR_TEST_SAMPLE_TIMEOUT_S = 5.0
MOTOR_TEST_STATUS_MAX_AGE_S = 0.75
MOTOR_TEST_COMPLETION_MARGIN_S = 2.0


def _bench_duty_arg(value: str) -> int:
    try:
        duty = int(value)
    except ValueError as exc:
        raise argparse.ArgumentTypeError("bench duty must be an integer from -35 to 35") from exc
    if duty < -35 or duty > 35:
        raise argparse.ArgumentTypeError("bench duty must be between -35 and 35 percent")
    return duty


def _wheel_state_key(ws: WheelState | None) -> tuple[int, int, int] | None:
    if ws is None:
        return None
    return (int(ws.boot_id), int(ws.sample_seq), int(ws.mcu_stamp_us))


def _encoder_counter_delta(initial: int, final: int) -> int:
    """Return a signed int64 counter delta, including the one-wrap case."""
    raw = int(final) - int(initial)
    int64_modulus = 1 << 64
    int64_half_range = 1 << 63
    if raw > int64_half_range:
        raw -= int64_modulus
    elif raw < -int64_half_range:
        raw += int64_modulus
    return raw


def _wait_for_fresh_disarmed_wheel_state(
    cli,
    *,
    label: str,
    previous_key: tuple[int, int, int] | None,
    expected_boot_id: int | None,
    min_mcu_stamp_us: int | None = None,
    timeout_s: float = MOTOR_TEST_SAMPLE_TIMEOUT_S,
) -> tuple[WheelState | None, McuStatus | None, str | None]:
    """Wait for a new, valid, disarmed WheelState/status pair.

    A cached ROS message is not a baseline.  The sample must be newer than the
    caller's reference, all four encoder channels must be valid, the MCU boot
    ID must remain stable, and the status must still describe a disarmed,
    fault-free MCU.  This is deliberately host-side and does not alter the
    firmware motor-test contract.
    """
    deadline = time.monotonic() + timeout_s
    last_reason = "missing_wheel_state"
    while time.monotonic() < deadline:
        snap = cli.snapshot()
        ws = snap.get("wheel_state")
        status = snap.get("mcu_status")
        wheel_age = snap.get("wheel_age_s")
        status_age = snap.get("mcu_age_s")

        if ws is None or wheel_age is None or float(wheel_age) > CALIBRATION_MAX_TOPIC_AGE_S:
            last_reason = "stale_or_missing_wheel_state"
        elif status is None or status_age is None or float(status_age) > MOTOR_TEST_STATUS_MAX_AGE_S:
            last_reason = "stale_or_missing_mcu_status"
        elif int(ws.boot_id) == 0 or int(status.boot_id) == 0:
            last_reason = "invalid_zero_boot_id"
        elif int(ws.boot_id) != int(status.boot_id):
            return None, status, "telemetry_boot_mismatch"
        elif expected_boot_id is not None and int(ws.boot_id) != expected_boot_id:
            return None, status, "mcu_reboot_detected"
        elif previous_key is not None and int(ws.boot_id) != previous_key[0]:
            return None, status, "mcu_reboot_detected"
        elif min_mcu_stamp_us is not None and int(ws.mcu_stamp_us) <= min_mcu_stamp_us:
            last_reason = "waiting_for_post_completion_sample"
        elif previous_key is not None and int(ws.mcu_stamp_us) <= previous_key[2]:
            last_reason = "waiting_for_new_wheel_state_sample"
        elif not all(bool(v) for v in ws.encoder_valid):
            last_reason = "invalid_encoder_sample"
        elif int(status.state) != WheelState.STATE_DISARMED:
            last_reason = f"mcu_not_disarmed_state_{int(status.state)}"
        elif bool(status.wheel_test_active):
            last_reason = "wheel_test_still_active"
        elif int(status.fault_flags) != 0:
            last_reason = "mcu_fault_active"
        else:
            return ws, status, None

        time.sleep(0.02)
    return None, None, f"{label}:{last_reason}"


def _wait_for_wheel_test_completion(
    cli,
    *,
    expected_boot_id: int,
    request_status_stamp_us: int,
    timeout_s: float,
) -> tuple[McuStatus | None, str]:
    """Wait for a fresh MCU completion result, not merely service acceptance."""
    result_names = {
        McuStatus.TEST_RESULT_NONE: "NONE",
        McuStatus.TEST_RESULT_RUNNING: "RUNNING",
        McuStatus.TEST_RESULT_COMPLETED: "COMPLETED",
        McuStatus.TEST_RESULT_CANCELLED: "CANCELLED",
        McuStatus.TEST_RESULT_FAULTED: "FAULTED",
    }
    deadline = time.monotonic() + timeout_s
    last_status: McuStatus | None = None
    seen_running = False
    while time.monotonic() < deadline:
        snap = cli.snapshot()
        status = snap.get("mcu_status")
        age = snap.get("mcu_age_s")
        if status is None or age is None or float(age) > MOTOR_TEST_STATUS_MAX_AGE_S:
            time.sleep(0.02)
            continue
        last_status = status
        if int(status.boot_id) != expected_boot_id:
            return status, "MCU_REBOOT_DETECTED"
        if int(status.mcu_stamp_us) <= request_status_stamp_us:
            time.sleep(0.02)
            continue

        result_code = int(status.wheel_test_last_result)
        result_name = result_names.get(result_code, f"UNKNOWN_{result_code}")
        if (
            result_code == McuStatus.TEST_RESULT_RUNNING
            or bool(status.wheel_test_active)
            or int(status.state) == WheelState.STATE_WHEEL_TEST
        ):
            # A previously completed test remains in wheel_test_last_result
            # until the next request.  Require evidence that this accepted
            # request actually entered WHEEL_TEST before trusting COMPLETED.
            seen_running = True
        if result_code == McuStatus.TEST_RESULT_FAULTED or int(status.fault_flags) != 0:
            return status, "FAULTED"
        if result_code == McuStatus.TEST_RESULT_CANCELLED:
            return status, "CANCELLED"
        if (
            result_code == McuStatus.TEST_RESULT_COMPLETED
            and not bool(status.wheel_test_active)
            and int(status.state) == WheelState.STATE_DISARMED
            and seen_running
        ):
            return status, "COMPLETED"
        if result_code not in {
            McuStatus.TEST_RESULT_NONE,
            McuStatus.TEST_RESULT_RUNNING,
            McuStatus.TEST_RESULT_COMPLETED,
        }:
            return status, result_name
        time.sleep(0.02)
    if last_status is not None and int(last_status.boot_id) != expected_boot_id:
        return last_status, "MCU_REBOOT_DETECTED"
    return last_status, "COMPLETION_TIMEOUT"


def _motor_test_report(
    *,
    args: argparse.Namespace,
    service_accepted: bool,
    completion_result: str,
    initial_counts: list[int] | None = None,
    final_counts: list[int] | None = None,
    encoder_deltas: list[int] | None = None,
    baseline: WheelState | None = None,
    final: WheelState | None = None,
    response: Any = None,
    cancel_response: Any = None,
    service_timeout: bool = False,
) -> None:
    report = {
        "accepted": bool(service_accepted),
        "service_accepted": bool(service_accepted),
        "completion_result": completion_result,
        "requested_wheel": args.wheel.upper(),
        "wheel_mask": 1 << WHEEL_NAMES.index(args.wheel.upper()) if args.wheel.upper() != "ALL" else 15,
        "mode": "RPM" if args.rpm is not None else "DUTY",
        "duration_ms": int(args.duration_ms),
        "duty_pct": int(args.duty),
        "target_rpm": float(args.rpm) if args.rpm is not None else None,
        "initial_counts": initial_counts,
        "final_counts": final_counts,
        "encoder_deltas": encoder_deltas,
        "actual_deltas": encoder_deltas,
        "boot_id": int(baseline.boot_id) if baseline is not None else None,
        "baseline_sample_seq": int(baseline.sample_seq) if baseline is not None else None,
        "final_sample_seq": int(final.sample_seq) if final is not None else None,
        "reject_reason": int(response.reject_reason) if response is not None and hasattr(response, "reject_reason") else None,
        "response_state": int(response.state) if response is not None and hasattr(response, "state") else None,
        "service_timeout": bool(service_timeout),
        "cancel_accepted": bool(cancel_response.accepted) if cancel_response is not None else None,
    }
    print(json.dumps(report, indent=2))


def _default_repo_root() -> Path:
    env = os.environ.get("KARV2_REPO_ROOT")
    if env:
        return Path(env)
    cwd = Path.cwd()
    if (cwd / "config" / "robot_profile.yaml").is_file():
        return cwd
    here = Path(__file__).resolve()
    for parent in here.parents:
        if (parent / "config" / "robot_profile.yaml").is_file():
            return parent
    return cwd


def _robot_profile_path(args: argparse.Namespace) -> Path:
    return Path(args.robot_profile) if getattr(args, "robot_profile", None) else (_default_repo_root() / "config" / "robot_profile.yaml")


def _mission_profile_path(args: argparse.Namespace) -> Path:
    return Path(args.mission_profile) if getattr(args, "mission_profile", None) else (_default_repo_root() / "config" / "mission_igvc_draft.yaml")


def _fresh_disarmed_wheel_state(cli, *, label: str) -> WheelState | None:
    snap = cli.snapshot()
    ws = snap.get("wheel_state")
    age = snap.get("wheel_age_s")
    status = snap.get("mcu_status")
    if ws is None or age is None or float(age) > CALIBRATION_MAX_TOPIC_AGE_S:
        print(f"ERROR: {label} requires fresh /karv2/mcu/wheel_state telemetry (age={age}).", file=sys.stderr)
        return None
    if status is None or int(status.state) != WheelState.STATE_DISARMED:
        state = int(status.state) if status is not None else "unknown"
        print(f"ERROR: {label} requires MCU DISARMED state (state={state}).", file=sys.stderr)
        return None
    if bool(status.wheel_test_active):
        print(f"ERROR: {label} cannot run while a wheel test is active.", file=sys.stderr)
        return None
    return ws


def _config_matches_profile(response: Any, raw_profile: dict[str, Any]) -> bool:
    if response is None or not bool(response.accepted) or not bool(response.persisted):
        return False

    def _close(actual: Any, expected: Any) -> bool:
        return math.isclose(float(actual), float(expected), rel_tol=1e-5, abs_tol=1e-4)

    expected = raw_profile["wheels"]
    for actual_values, expected_entry in (
        (response.encoder_ppr, expected["encoder_ppr"]),
        (response.pid_kp, expected["pid_kp"]),
        (response.pid_ki, expected["pid_ki"]),
        (response.pid_kd, expected["pid_kd"]),
        (response.pid_ff, expected["pid_ff"]),
    ):
        if len(actual_values) != 4 or any(not _close(a, e) for a, e in zip(actual_values, expected_entry["value"])):
            return False
    if list(response.motor_invert) != [int(x) for x in expected["motor_invert"]["value"]]:
        return False
    mcu = raw_profile["mcu"]
    return (
        int(response.max_duty_pct) == int(mcu["max_duty_pct"]["value"])
        and _close(response.max_rpm, mcu["max_rpm"]["value"])
        and int(response.watchdog_ms) == int(mcu["watchdog_ms"]["value"])
        and int(response.reversal_deadtime_ms) == int(mcu["reversal_deadtime_ms"]["value"])
        and int(response.stall_timeout_ms) == int(mcu["stall_timeout_ms"]["value"])
    )


def _cmd_doctor(args: argparse.Namespace) -> int:
    root = _default_repo_root()
    rpath = _robot_profile_path(args)
    mpath = _mission_profile_path(args)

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

    serial_links = []
    for p in ("/dev/karv2_esp32", "/dev/karv2_rplidar"):
        if Path(p).exists():
            serial_links.append(p)
    by_id = sorted(str(x) for x in Path("/dev/serial/by-id").glob("*")) if Path("/dev/serial/by-id").is_dir() else []
    report["checks"]["serial_devices"] = {"karv2_symlinks": serial_links, "by_id": by_id}

    if not args.offline:
        from .ros_client import KarV2RosClient
        cli = KarV2RosClient()
        try:
            time.sleep(1.0)
            snap = cli.snapshot()
            ms = snap["mcu_status"]
            sup = snap["sup_status"]
            sc = snap["scan"]
            report["checks"]["ros_live"] = {
                "mcu_online": ms is not None and (snap["mcu_age_s"] or 99) < 2.0,
                "mcu_state": int(ms.state) if ms else None,
                "mcu_ppr_calibrated": bool(ms.ppr_calibrated) if ms else None,
                "mcu_fault_flags": int(ms.fault_flags) if ms else None,
                "supervisor_online": sup is not None and (snap["sup_age_s"] or 99) < 2.0,
                "scan_online": sc is not None and (snap["scan_age_s"] or 99) < 1.5,
                "tf_ready": bool(sup.tf_ready) if sup else None,
            }
        finally:
            cli.close(release_manual_motion=False)

    if args.json:
        print(json.dumps(report, indent=2))
    else:
        print("=== KarV2 Doctor Report ===")
        print(json.dumps(report, indent=2))
    ok = report["checks"]["robot_profile"]["ok"] and report["checks"]["disk_free_gb"]["ok"]
    return 0 if ok else 1


def _cmd_status(args: argparse.Namespace) -> int:
    from .ros_client import KarV2RosClient
    cli = KarV2RosClient()
    try:
        deadline = time.monotonic() + CLI_DISCOVERY_TIMEOUT_S
        while cli.snapshot()["mcu_status"] is None and time.monotonic() < deadline:
            time.sleep(0.05)
        snap = cli.snapshot()
        ms = snap["mcu_status"]
        ws = snap["wheel_state"]
        sup = snap["sup_status"]
        mis = snap["mission_status"]
        payload = {
            "mcu_online": ms is not None,
            "mcu_state": int(ms.state) if ms else None,
            "mcu_config_rev": int(ms.config_rev) if ms else None,
            "mcu_ppr_calibrated": bool(ms.ppr_calibrated) if ms else None,
            "mcu_fault_flags": int(ms.fault_flags) if ms else None,
            "physical_inhibit": int(ms.physical_inhibit) if ms else None,
            "wheel_counts": [int(x) for x in ws.encoder_count] if ws else None,
            "wheel_rpm": [round(float(x), 2) for x in ws.measured_rpm] if ws else None,
            "supervisor_armed": bool(sup.armed) if sup else None,
            "supervisor_gate_reason": int(sup.gate_reason) if sup else None,
            "mission_state": int(mis.state) if mis else None,
            "mission_step": f"{int(mis.step_index)}/{int(mis.total_steps)}" if mis else None,
        }
        print(json.dumps(payload, indent=2))
        return 0 if ms is not None else 1
    finally:
        cli.close(release_manual_motion=False)


def _cmd_diagnostics(args: argparse.Namespace) -> int:
    from .ros_client import KarV2RosClient

    if not math.isfinite(args.duration_s) or not 1.0 <= args.duration_s <= 120.0:
        print("ERROR: --duration-s must be between 1 and 120 seconds.", file=sys.stderr)
        return 2
    raw, summary = load_and_validate_robot_profile(_robot_profile_path(args))
    targets = {
        "status": float(raw["mcu"]["status_hz"]),
        "wheel": float(raw["mcu"]["wheel_state_hz"]),
        "imu": float(raw["mcu"]["imu_hz"]),
        "scan": float(raw["sensors"]["lidar"].get("scan_frequency_hz", 0.0)),
    }
    cli = KarV2RosClient()
    try:
        deadline = time.monotonic() + args.duration_s
        while time.monotonic() < deadline:
            time.sleep(0.1)
        streams = cli.stream_stats()
    finally:
        cli.close(release_manual_motion=False)

    report: dict[str, Any] = {
        "duration_s": args.duration_s,
        "profile_revision": summary.revision,
        "streams": {},
    }
    required = {"status", "wheel", "imu"}
    if args.require_scan:
        required.add("scan")
    all_ok = True
    for name, stats in streams.items():
        target = targets[name]
        observed = float(stats["observed_hz"] or 0.0)
        count = int(stats["count"] or 0)
        within = count >= 2 and target > 0.0 and abs(observed - target) / target <= 0.20
        present = count > 0
        ok = bool(within) if name in required else present
        if name in required and not ok:
            all_ok = False
        report["streams"][name] = {
            **stats,
            "target_hz": target,
            "within_20pct": within,
            "required": name in required,
            "ok": ok,
        }
    report["ok"] = all_ok
    print(json.dumps(report, indent=2))
    return 0 if all_ok else 1


def _cmd_stop(args: argparse.Namespace) -> int:
    from .ros_client import KarV2RosClient
    cli = KarV2RosClient()
    try:
        time.sleep(0.4)
        res = cli.stop_all(abort_mission=True)
        print(json.dumps({"stop_requested": True, "acks": res}, indent=2))
        return 0
    finally:
        cli.close(release_manual_motion=False)


def _cmd_clear(args: argparse.Namespace) -> int:
    from .ros_client import KarV2RosClient
    cli = KarV2RosClient()
    try:
        time.sleep(0.4)
        res = cli.clear_stop_and_fault()
        if res is None:
            print("ERROR: supervisor/mcu clear service unavailable", file=sys.stderr)
            return 1
        accepted = bool(getattr(res, "accepted", False))
        payload = {
            "accepted": accepted,
            "mcu_state": int(getattr(res, "mcu_state", getattr(res, "state", 0))),
            "gate_reason": int(getattr(res, "gate_reason", 0)),
        }
        print(json.dumps(payload, indent=2))
        return 0 if accepted else 1
    finally:
        cli.close(release_manual_motion=False)


def _cmd_arm(args: argparse.Namespace) -> int:
    from .ros_client import KarV2RosClient
    if not args.confirm:
        print("Refusing to arm without --confirm flag.", file=sys.stderr)
        return 2
    cli = KarV2RosClient()
    try:
        time.sleep(0.5)
        action = (
            SupervisorArm.Request.ACTION_ARM_AUTONOMY_RPM
            if args.mode == "autonomy"
            else SupervisorArm.Request.ACTION_ARM_BENCH_DUTY
        )
        owner = WheelCommand.OWNER_AUTONOMY if args.mode == "autonomy" else WheelCommand.OWNER_MANUAL_BENCH
        res = cli.supervisor_arm(
            action=action,
            owner_id=owner,
            max_duty_pct=args.max_duty,
            max_rpm=args.max_rpm,
        )
        if res is None:
            print("ERROR: supervisor/arm service unavailable", file=sys.stderr)
            return 1
        print(json.dumps({"accepted": bool(res.accepted), "gate_reason": int(res.gate_reason), "session_id": int(res.session_id)}))
        return 0 if res.accepted else 1
    finally:
        cli.close(release_manual_motion=False)


def _cmd_motor_test(args: argparse.Namespace) -> int:
    from .ros_client import KarV2RosClient
    mask_map = {"FL": 1, "FR": 2, "RL": 4, "RR": 8, "ALL": 15}
    mask = mask_map[args.wheel.upper()]
    if not args.cancel and not args.confirm:
        print("ERROR: motor-test requires --confirm (wheels secured/lifted & physical cutoff ready).", file=sys.stderr)
        return 2

    cli = KarV2RosClient()

    def _on_sig(signum, frame):
        cli.wheel_test(wheel_mask=0, mode=1, duty_pct=0, target_rpm=0.0, duration_ms=50, cancel=True)
        sys.exit(130)

    signal.signal(signal.SIGINT, _on_sig)
    signal.signal(signal.SIGTERM, _on_sig)
    try:
        time.sleep(0.5)
        # Cancellation is a safety operation, not a measurement operation. It
        # must remain usable when telemetry has already gone stale or the
        # encoder stream is unavailable; do not require a baseline before
        # issuing the authoritative cancel request.
        if args.cancel:
            res = cli.wheel_test(
                wheel_mask=0,
                mode=McuWheelTest.Request.TEST_MODE_DUTY,
                duty_pct=0,
                target_rpm=0.0,
                duration_ms=50,
                cancel=True,
            )
            if res is None:
                print("ERROR: motor-test cancel service timeout/unavailable.", file=sys.stderr)
                _motor_test_report(
                    args=args,
                    service_accepted=False,
                    completion_result="SERVICE_TIMEOUT_OR_UNAVAILABLE",
                    service_timeout=True,
                )
                return 1
            if not res.accepted:
                print(f"ERROR: motor-test cancel rejected (reason={int(res.reject_reason)}).", file=sys.stderr)
                _motor_test_report(
                    args=args,
                    service_accepted=False,
                    completion_result="REJECTED",
                    response=res,
                )
                return 1
            _motor_test_report(
                args=args,
                service_accepted=True,
                completion_result="CANCEL_REQUEST_ACCEPTED",
                response=res,
            )
            return 0

        initial_snapshot = cli.snapshot()
        anchor_ws = initial_snapshot.get("wheel_state")
        anchor_status = initial_snapshot.get("mcu_status")
        anchor_key = _wheel_state_key(anchor_ws)
        anchor_boot_id = None
        if anchor_ws is not None and anchor_status is not None:
            if int(anchor_ws.boot_id) != int(anchor_status.boot_id):
                _motor_test_report(
                    args=args,
                    service_accepted=False,
                    completion_result="TELEMETRY_BOOT_MISMATCH",
                )
                return 1
            anchor_boot_id = int(anchor_ws.boot_id)
        elif anchor_ws is not None:
            anchor_boot_id = int(anchor_ws.boot_id)
        elif anchor_status is not None:
            anchor_boot_id = int(anchor_status.boot_id)

        baseline, baseline_status, baseline_error = _wait_for_fresh_disarmed_wheel_state(
            cli,
            label="motor-test baseline",
            previous_key=anchor_key,
            expected_boot_id=anchor_boot_id,
        )
        if baseline is None or baseline_status is None:
            print(f"ERROR: motor-test baseline unavailable: {baseline_error}", file=sys.stderr)
            _motor_test_report(
                args=args,
                service_accepted=False,
                completion_result="BASELINE_UNAVAILABLE",
            )
            return 1

        if baseline_status.physical_inhibit != WheelState.INHIBIT_RELEASED_RUN:
            print("ERROR: motor-test requires released GPIO4 feedback.", file=sys.stderr)
            return 1
        if args.rpm is None and abs(args.duty) > min(35, baseline_status.max_duty_pct):
            print("ERROR: duty exceeds active MCU ceiling.", file=sys.stderr)
            return 1
        start_counts = [int(x) for x in baseline.encoder_count]
        expected_boot_id = int(baseline.boot_id)
        request_status_stamp_us = int(baseline_status.mcu_stamp_us)
        mode = McuWheelTest.Request.TEST_MODE_RPM if args.rpm is not None else McuWheelTest.Request.TEST_MODE_DUTY
        res = cli.wheel_test(
            wheel_mask=mask,
            mode=mode,
            duty_pct=args.duty,
            target_rpm=args.rpm or 0.0,
            duration_ms=args.duration_ms,
            cancel=args.cancel,
        )
        if res is None:
            print("ERROR: motor-test service timeout/unavailable; attempting a safe cancel.", file=sys.stderr)
            cancel_res = cli.wheel_test(
                wheel_mask=0,
                mode=McuWheelTest.Request.TEST_MODE_DUTY,
                duty_pct=0,
                target_rpm=0.0,
                duration_ms=50,
                cancel=True,
            )
            _motor_test_report(
                args=args,
                service_accepted=False,
                completion_result="SERVICE_TIMEOUT_OR_UNAVAILABLE",
                initial_counts=start_counts,
                baseline=baseline,
                cancel_response=cancel_res,
                service_timeout=True,
            )
            return 1
        if not res.accepted:
            print(f"ERROR: motor-test rejected (reason={int(res.reject_reason)}).", file=sys.stderr)
            _motor_test_report(
                args=args,
                service_accepted=False,
                completion_result="REJECTED",
                initial_counts=start_counts,
                baseline=baseline,
                response=res,
            )
            return 1
        completion_status, completion_result = _wait_for_wheel_test_completion(
            cli,
            expected_boot_id=expected_boot_id,
            request_status_stamp_us=request_status_stamp_us,
            timeout_s=max(3.0, (float(args.duration_ms) / 1000.0) + MOTOR_TEST_COMPLETION_MARGIN_S),
        )
        if completion_result != "COMPLETED" or completion_status is None:
            print(f"ERROR: motor-test did not complete successfully: {completion_result}", file=sys.stderr)
            cancel_res = None
            if completion_result == "COMPLETION_TIMEOUT":
                cancel_res = cli.wheel_test(
                    wheel_mask=0,
                    mode=McuWheelTest.Request.TEST_MODE_DUTY,
                    duty_pct=0,
                    target_rpm=0.0,
                    duration_ms=50,
                    cancel=True,
                )
            _motor_test_report(
                args=args,
                service_accepted=True,
                completion_result=completion_result,
                initial_counts=start_counts,
                baseline=baseline,
                response=res,
                cancel_response=cancel_res,
            )
            return 1

        after, _, post_error = _wait_for_fresh_disarmed_wheel_state(
            cli,
            label="motor-test final sample",
            previous_key=_wheel_state_key(baseline),
            expected_boot_id=expected_boot_id,
            min_mcu_stamp_us=int(completion_status.mcu_stamp_us),
        )
        if after is None:
            print(f"ERROR: motor-test final encoder sample unavailable: {post_error}", file=sys.stderr)
            _motor_test_report(
                args=args,
                service_accepted=True,
                completion_result="POST_SAMPLE_UNAVAILABLE",
                initial_counts=start_counts,
                baseline=baseline,
                response=res,
            )
            return 1

        end_counts = [int(x) for x in after.encoder_count]
        deltas = [_encoder_counter_delta(start_counts[i], end_counts[i]) for i in range(4)]
        _motor_test_report(
            args=args,
            service_accepted=True,
            completion_result="COMPLETED",
            initial_counts=start_counts,
            final_counts=end_counts,
            encoder_deltas=deltas,
            baseline=baseline,
            final=after,
            response=res,
        )
        return 0
    finally:
        cli.close(release_manual_motion=True)


def _sync_profile_to_mcu(cli, raw_profile: dict[str, Any]) -> bool:
    cur = cli.read_mcu_config()
    if cur is None or not cur.accepted:
        return False
    req = McuConfig.Request(
        operation=McuConfig.Request.OP_COMMIT_NVS,
        expected_config_rev=cur.config_rev,
        encoder_ppr=[float(x) for x in raw_profile["wheels"]["encoder_ppr"]["value"]],
        motor_invert=[int(x) for x in raw_profile["wheels"]["motor_invert"]["value"]],
        pid_kp=[float(x) for x in raw_profile["wheels"]["pid_kp"]["value"]],
        pid_ki=[float(x) for x in raw_profile["wheels"]["pid_ki"]["value"]],
        pid_kd=[float(x) for x in raw_profile["wheels"]["pid_kd"]["value"]],
        pid_ff=[float(x) for x in raw_profile["wheels"]["pid_ff"]["value"]],
        max_duty_pct=int(raw_profile["mcu"]["max_duty_pct"]["value"]),
        max_rpm=float(raw_profile["mcu"]["max_rpm"]["value"]),
        watchdog_ms=int(raw_profile["mcu"]["watchdog_ms"]["value"]),
        reversal_deadtime_ms=int(raw_profile["mcu"]["reversal_deadtime_ms"]["value"]),
        stall_timeout_ms=int(raw_profile["mcu"]["stall_timeout_ms"]["value"]),
    )
    res = cli.write_mcu_config(req)
    if res is None or not res.accepted or not res.persisted:
        return False
    readback = cli.read_mcu_config()
    return _config_matches_profile(readback, raw_profile)


def _cmd_calibrate(args: argparse.Namespace) -> int:
    from .ros_client import KarV2RosClient
    rpath = _robot_profile_path(args)
    raw, summary = load_and_validate_robot_profile(rpath)
    updated = copy.deepcopy(raw)
    cli = KarV2RosClient()
    try:
        time.sleep(0.6)
        if args.cal_cmd == "encoder":
            if args.samples < 2:
                print("ERROR: At least 2 samples are required for PPR calibration.", file=sys.stderr)
                return 2
            wheels_to_cal = list(range(4)) if args.wheel.upper() == "ALL" else [WHEEL_NAMES.index(args.wheel.upper())]
            for idx in wheels_to_cal:
                wname = WHEEL_NAMES[idx]
                print(f"\n=== Encoder PPR Calibration: {wname} ({args.samples} samples) ===")
                samples: list[tuple[int, int, float]] = []
                for s_idx in range(args.samples):
                    input(f"[{wname} sample {s_idx + 1}/{args.samples}] Mark wheel reference, ensure disarmed, press Enter to capture START count...")
                    ws0 = _fresh_disarmed_wheel_state(cli, label=f"{wname} encoder sample start")
                    if ws0 is None or not bool(ws0.encoder_valid[idx]):
                        print(f"No valid /karv2/mcu/wheel_state encoder reading for {wname}!", file=sys.stderr)
                        return 1
                    c0 = int(ws0.encoder_count[idx])
                    turns_txt = input(f"Rotate {wname} wheel manually (or run supervised spin) for exact turns, then enter turns count [default 1.0]: ").strip()
                    try:
                        turns = float(turns_txt) if turns_txt else 1.0
                    except ValueError:
                        print(f"Invalid turns value: {turns_txt!r}", file=sys.stderr)
                        return 2
                    ws1 = _fresh_disarmed_wheel_state(cli, label=f"{wname} encoder sample end")
                    if ws1 is None or not bool(ws1.encoder_valid[idx]):
                        print(f"Lost /karv2/mcu/wheel_state encoder reading for {wname}!", file=sys.stderr)
                        return 1
                    c1 = int(ws1.encoder_count[idx])
                    print(f"  Captured delta={c1 - c0} counts over {turns} turns")
                    samples.append((c0, c1, turns))
                try:
                    res = compute_ppr_from_samples(samples)
                except ValueError as exc:
                    print(f"ERROR: {exc}", file=sys.stderr)
                    return 2
                print(f"  Result {wname}: mean_ppr={res.mean_ppr:.2f}, spread={res.spread_pct:.2f}%")
                if res.warning or res.mean_ppr < 1.0:
                    print(f"  REJECTED: {res.warning or 'mean PPR is below 1.0 count/rev'}", file=sys.stderr)
                    return 2
                updated["wheels"]["encoder_ppr"]["value"][idx] = round(res.mean_ppr, 3)
            updated["wheels"]["encoder_ppr"]["origin"] = "measured"

        elif args.cal_cmd == "invert":
            inv_vals = list(updated["wheels"]["motor_invert"]["value"])
            changed = False
            for idx, key in enumerate(("fl", "fr", "rl", "rr")):
                val = getattr(args, key)
                if val is not None:
                    inv_vals[idx] = int(val)
                    changed = True
            if not changed:
                print(f"Current motor_invert (FL, FR, RL, RR): {inv_vals}")
                return 0
            updated["wheels"]["motor_invert"]["value"] = inv_vals
            updated["wheels"]["motor_invert"]["origin"] = "measured"

        elif args.cal_cmd == "imu":
            if not math.isfinite(args.duration_s) or args.duration_s < 1.0:
                print("ERROR: --duration-s must be at least 1 second.", file=sys.stderr)
                return 2
            print(f"Collecting stationary IMU samples for {args.duration_s:.1f}s (keep rover completely still)...")
            with cli._lock:
                cli.imu_samples.clear()
            time.sleep(args.duration_s)
            with cli._lock:
                gyros = [tuple(float(x) for x in m.gyro_rad_s) for m in cli.imu_samples if m.valid]
                accels = [tuple(float(x) for x in m.accel_m_s2) for m in cli.imu_samples if m.valid]
            try:
                res = compute_imu_calibration(gyros, accels)
            except ValueError as exc:
                print(f"ERROR: {exc}", file=sys.stderr)
                return 1
            print(json.dumps({
                "samples": res.sample_count,
                "gyro_bias_rad_s": [round(x, 6) for x in res.gyro_bias_rad_s],
                "accel_mean_m_s2": [round(x, 5) for x in res.accel_mean_m_s2],
                "gravity_norm": round(res.gravity_norm_m_s2, 4),
                "z_up_aligned": res.z_up_aligned,
                "warnings": res.warnings,
            }, indent=2))
            if res.warnings:
                print("IMU calibration was not saved: resolve every stationary-capture warning and rerun.", file=sys.stderr)
                return 2
            updated["sensors"]["imu"]["gyro_bias_rad_s"]["value"] = [round(x, 6) for x in res.gyro_bias_rad_s]
            updated["sensors"]["imu"]["gyro_bias_rad_s"]["origin"] = "measured"
            updated["sensors"]["imu"]["gyro_variance_rad2_s2"]["value"] = round(max(res.gyro_variance_rad2_s2), 6)
            updated["sensors"]["imu"]["gyro_variance_rad2_s2"]["origin"] = "measured"

        elif args.cal_cmd == "geometry":
            if args.measured_distance_m is None and args.turns is None:
                print("Specify --measured-distance-m and/or --turns.", file=sys.stderr)
                return 2
            if args.measured_distance_m is not None:
                ws0 = _fresh_disarmed_wheel_state(cli, label="straight-roll geometry calibration")
                if ws0 is None or not all(bool(x) for x in ws0.encoder_valid):
                    print("No valid WheelState telemetry!", file=sys.stderr)
                    return 1
                c0 = list(ws0.encoder_count)
                input(f"Roll rover straight forward exactly {args.measured_distance_m:.3f} m and press Enter...")
                ws1 = _fresh_disarmed_wheel_state(cli, label="straight-roll geometry calibration end")
                if ws1 is None or not all(bool(x) for x in ws1.encoder_valid):
                    print("Lost WheelState telemetry!", file=sys.stderr)
                    return 1
                deltas = [int(ws1.encoder_count[i]) - int(c0[i]) for i in range(4)]
                try:
                    d_new = compute_wheel_diameter_from_roll(args.measured_distance_m, deltas, summary.encoder_ppr)
                except ValueError as exc:
                    print(f"ERROR: {exc}", file=sys.stderr)
                    return 2
                print(f"Calibrated wheel_diameter_m = {d_new:.5f} m (was {summary.wheel_diameter_m:.5f} m)")
                updated["geometry"]["wheel_diameter_m"]["value"] = round(d_new, 5)
                updated["geometry"]["wheel_diameter_m"]["origin"] = "measured"
            if args.turns is not None:
                ws0 = _fresh_disarmed_wheel_state(cli, label="rotation geometry calibration")
                if ws0 is None or not all(bool(x) for x in ws0.encoder_valid):
                    print("No valid WheelState telemetry!", file=sys.stderr)
                    return 1
                c0 = list(ws0.encoder_count)
                input(f"Rotate rover in-place exactly {args.turns:.2f} full CCW turns and press Enter...")
                ws1 = _fresh_disarmed_wheel_state(cli, label="rotation geometry calibration end")
                if ws1 is None or not all(bool(x) for x in ws1.encoder_valid):
                    print("Lost WheelState telemetry!", file=sys.stderr)
                    return 1
                deltas = [abs(int(ws1.encoder_count[i]) - int(c0[i])) for i in range(4)]
                try:
                    b_new = compute_effective_track_from_rotation(deltas, summary.encoder_ppr, updated["geometry"]["wheel_diameter_m"]["value"], args.turns)
                except ValueError as exc:
                    print(f"ERROR: {exc}", file=sys.stderr)
                    return 2
                print(f"Calibrated effective_track_width_m = {b_new:.5f} m")
                updated["geometry"]["effective_track_width_m"]["value"] = round(b_new, 5)
                updated["geometry"]["effective_track_width_m"]["origin"] = "measured"

        elif args.cal_cmd == "pid":
            gain_updates = any(v is not None for v in (args.kp, args.ki, args.kd, args.ff))
            if gain_updates:
                indices = list(range(4)) if args.wheel.upper() == "ALL" else [WHEEL_NAMES.index(args.wheel.upper())]
                for idx in indices:
                    if args.kp is not None:
                        updated["wheels"]["pid_kp"]["value"][idx] = round(float(args.kp), 4)
                    if args.ki is not None:
                        updated["wheels"]["pid_ki"]["value"][idx] = round(float(args.ki), 4)
                    if args.kd is not None:
                        updated["wheels"]["pid_kd"]["value"][idx] = round(float(args.kd), 4)
                    if args.ff is not None:
                        updated["wheels"]["pid_ff"]["value"][idx] = round(float(args.ff), 4)
                for pkey, val in (("pid_kp", args.kp), ("pid_ki", args.ki), ("pid_kd", args.kd), ("pid_ff", args.ff)):
                    if val is not None:
                        updated["wheels"][pkey]["origin"] = "measured"

            if args.run_test or not gain_updates:
                if args.wheel.upper() == "ALL":
                    print("PID step test requires a single wheel (--wheel FL|FR|RL|RR).", file=sys.stderr)
                    return 2
                if not args.confirm:
                    print("PID step test requires --confirm (wheels lifted/secured).", file=sys.stderr)
                    return 2
                w_idx = WHEEL_NAMES.index(args.wheel.upper())
                mask = 1 << w_idx
                with cli._lock:
                    cli.wheel_samples.clear()
                t0 = time.monotonic()
                res = cli.wheel_test(
                    wheel_mask=mask,
                    mode=McuWheelTest.Request.TEST_MODE_RPM,
                    duty_pct=0,
                    target_rpm=args.target_rpm,
                    duration_ms=args.duration_ms,
                )
                if res is None or not res.accepted:
                    print(f"PID step test rejected: {res}", file=sys.stderr)
                    return 1
                time.sleep(args.duration_ms / 1000.0 + 0.1)
                with cli._lock:
                    pts = [((m.mcu_stamp_us / 1e6), float(m.measured_rpm[w_idx])) for m in cli.wheel_samples if m.rpm_valid[w_idx]]
                if len(pts) >= 5:
                    metrics = analyze_step_response(pts, args.target_rpm)
                    print(json.dumps({
                        "wheel": args.wheel.upper(),
                        "target_rpm": args.target_rpm,
                        "steady_state_rpm": round(metrics.steady_state_rpm, 2),
                        "overshoot_pct": round(metrics.overshoot_pct, 2),
                        "rise_time_s": round(metrics.rise_time_s, 3) if metrics.rise_time_s else None,
                        "elapsed_wall_s": round(time.monotonic() - t0, 2),
                    }, indent=2))
                else:
                    print("Insufficient valid RPM samples captured during step test.", file=sys.stderr)
                if not gain_updates:
                    return 0

        diffs = diff_profiles(raw, updated)
        if not diffs:
            print("No changes staged.")
            return 0
        print("\n=== Staged Profile Diff ===")
        for k, old_v, new_v in diffs:
            print(f"  {k}: {old_v} -> {new_v}")
        if not args.yes:
            ans = input("Commit changes to YAML (with backup) and MCU NVS? [y/N]: ").strip().lower()
            if ans != "y":
                print("Aborted without saving.")
                return 1
        updated["metadata"]["revision"] = int(raw["metadata"]["revision"]) + 1
        updated["metadata"]["calibration_date"] = dt.datetime.now(dt.timezone.utc).isoformat()
        backup = save_robot_profile_with_backup(rpath, updated)
        print(f"Saved {rpath} (backup: {backup})")
        if args.cal_cmd in {"encoder", "invert", "pid"}:
            synced = _sync_profile_to_mcu(cli, updated)
            print(f"MCU NVS commit: {'OK' if synced else 'FAILED/OFFLINE (run karv2 config sync-mcu later)'}")
        return 0
    finally:
        cli.close(release_manual_motion=True)


def _cmd_config(args: argparse.Namespace) -> int:
    rpath = _robot_profile_path(args)
    mpath = _mission_profile_path(args)
    if args.cfg_cmd == "validate":
        _, summary = load_and_validate_robot_profile(rpath)
        _, issues = validate_mission_profile(mpath, require_approved_for_live=True)
        print(json.dumps({
            "robot_profile_valid": True,
            "revision": summary.revision,
            "ppr_calibrated": summary.ppr_calibrated,
            "provisional_fields": list(summary.provisional_fields),
            "mission_live_ready": len(issues) == 0,
            "mission_blocking_issues": issues,
        }, indent=2))
        return 0
    if args.cfg_cmd == "show":
        print(rpath.read_text(encoding="utf-8"))
        return 0
    if args.cfg_cmd == "sync-mcu":
        from .ros_client import KarV2RosClient
        raw, _ = load_and_validate_robot_profile(rpath)
        cli = KarV2RosClient()
        try:
            time.sleep(0.6)
            ok = _sync_profile_to_mcu(cli, raw)
            print(f"sync-mcu: {'PASS' if ok else 'FAIL'}")
            return 0 if ok else 1
        finally:
            cli.close(release_manual_motion=False)
    if args.cfg_cmd == "rollback":
        src = Path(args.backup_file)
        if not src.is_file():
            print(f"Backup not found: {src}", file=sys.stderr)
            return 1
        load_and_validate_robot_profile(src)
        shutil.copy2(src, rpath)
        print(f"Rolled back {rpath} from {src}")
        return 0
    return 1


def _cmd_map(args: argparse.Namespace) -> int:
    maps_dir = _default_repo_root() / "maps"
    maps_dir.mkdir(parents=True, exist_ok=True)
    if args.map_cmd == "list":
        for f in sorted(maps_dir.glob("*.yaml")):
            print(f)
        return 0
    if args.map_cmd == "save":
        target = maps_dir / args.name
        cmd = ["ros2", "run", "nav2_map_server", "map_saver_cli", "-f", str(target)]
        return subprocess.call(cmd)
    return 1


def _cmd_mission(args: argparse.Namespace) -> int:
    mpath = _mission_profile_path(args)
    if args.mis_cmd == "check":
        _, issues = validate_mission_profile(mpath, require_approved_for_live=(not args.allow_sim_draft))
        print(json.dumps({"mission_profile": str(mpath), "ready": len(issues) == 0, "issues": issues}, indent=2))
        return 0 if not issues else 1

    from .ros_client import KarV2RosClient
    cli = KarV2RosClient()
    try:
        deadline = time.monotonic() + CLI_DISCOVERY_TIMEOUT_S
        while cli.snapshot()["mission_status"] is None and time.monotonic() < deadline:
            time.sleep(0.05)
        if args.mis_cmd == "status":
            ms = cli.snapshot()["mission_status"]
            if ms is None:
                print("No /karv2/mission/status active.")
                return 1
            print(json.dumps({
                "state": int(ms.state),
                "abort_reason": int(ms.abort_reason),
                "step": f"{int(ms.step_index)}/{int(ms.total_steps)}",
                "approved": bool(ms.mission_profile_approved),
                "ready_to_start": bool(ms.ready_to_start),
                "armed": bool(ms.armed),
                "pose_trusted": bool(ms.pose_trusted),
                "pose": [round(float(ms.pose_x_m), 3), round(float(ms.pose_y_m), 3), round(float(ms.pose_yaw_rad), 3)],
                "dwell_remaining_s": round(float(ms.dwell_remaining_s), 2),
            }, indent=2))
            return 0

        cmd_map = {
            "start": MissionCommand.Request.CMD_START,
            "abort": MissionCommand.Request.CMD_ABORT,
            "reset": MissionCommand.Request.CMD_RESET,
        }
        res = cli.mission_command(command=cmd_map[args.mis_cmd], confirm_approved=args.confirm)
        if res is None:
            print("ERROR: /karv2/mission/command service unavailable", file=sys.stderr)
            return 1
        print(json.dumps({"accepted": bool(res.accepted), "mission_state": int(res.mission_state), "abort_reason": int(res.abort_reason)}))
        return 0 if res.accepted else 1
    finally:
        cli.close(release_manual_motion=False)


def _cmd_record(args: argparse.Namespace) -> int:
    bags_dir = _default_repo_root() / "artifacts" / "bags"
    bags_dir.mkdir(parents=True, exist_ok=True)
    if args.rec_cmd == "list":
        for p in sorted(bags_dir.iterdir()):
            print(p)
        return 0
    if args.rec_cmd == "start":
        free_gb = shutil.disk_usage(bags_dir).free / (1024 ** 3)
        if free_gb < 1.0:
            print(f"Refusing to record bag: only {free_gb:.2f} GiB free (< 1.0 GiB)", file=sys.stderr)
            return 1
        stamp = dt.datetime.now(dt.timezone.utc).strftime("%Y%m%dT%H%M%SZ")
        out = args.output or str(bags_dir / f"karv2_{stamp}")
        topics = [
            "/karv2/mcu/wheel_state", "/karv2/mcu/imu", "/karv2/mcu/status",
            "/wheel/odom", "/imu/data_raw", "/odometry/filtered",
            "/scan", "/tf", "/tf_static", "/karv2/supervisor/status",
            "/karv2/mission/status", "/cmd_vel_safe",
        ]
        cmd = ["ros2", "bag", "record", "--max-bag-size", "268435456", "-o", out] + topics
        if args.duration_s > 0:
            cmd = ["timeout", str(args.duration_s)] + cmd
        rc = subprocess.call(cmd)
        return 0 if rc in {0, 124} else rc
    return 1


def _cmd_tui(args: argparse.Namespace) -> int:
    try:
        from .tui import run_tui
    except ImportError as exc:
        print(
            f"Textual TUI dependencies missing ({exc}). Install textual in your venv or use headless `karv2` subcommands.",
            file=sys.stderr,
        )
        return 1
    return run_tui(robot_profile=_robot_profile_path(args), mission_profile=_mission_profile_path(args))


def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(prog="karv2", description="KarV2-Autonomous operations, calibration & TUI CLI")
    p.add_argument("--robot-profile", default=None)
    p.add_argument("--mission-profile", default=None)
    sub = p.add_subparsers(dest="command", required=True)

    doc = sub.add_parser("doctor")
    doc.add_argument("--json", action="store_true")
    doc.add_argument("--offline", action="store_true")
    doc.set_defaults(func=_cmd_doctor)

    st = sub.add_parser("status")
    st.set_defaults(func=_cmd_status)

    diag = sub.add_parser("diagnostics")
    diag.add_argument("--duration-s", type=float, default=10.0)
    diag.add_argument("--require-scan", action="store_true")
    diag.add_argument("--json", action="store_true")
    diag.set_defaults(func=_cmd_diagnostics)

    stp = sub.add_parser("stop")
    stp.set_defaults(func=_cmd_stop)

    clr = sub.add_parser("clear")
    clr.set_defaults(func=_cmd_clear)

    arm = sub.add_parser("arm")
    arm.add_argument("--mode", choices=("bench", "autonomy"), required=True)
    arm.add_argument("--max-duty", type=int, default=35)
    arm.add_argument("--max-rpm", type=float, default=75.0)
    arm.add_argument("--confirm", action="store_true")
    arm.set_defaults(func=_cmd_arm)

    mt = sub.add_parser("motor-test")
    mt.add_argument("--wheel", choices=("FL", "FR", "RL", "RR", "ALL"), default="FL")
    mt.add_argument("--duty", type=_bench_duty_arg, default=20)
    mt.add_argument("--rpm", type=float, default=None)
    mt.add_argument("--duration-ms", type=int, default=500)
    mt.add_argument("--confirm", action="store_true")
    mt.add_argument("--cancel", action="store_true")
    mt.set_defaults(func=_cmd_motor_test)

    cal = sub.add_parser("calibrate")
    cal_sub = cal.add_subparsers(dest="cal_cmd", required=True)
    c_enc = cal_sub.add_parser("encoder")
    c_enc.add_argument("--wheel", choices=("FL", "FR", "RL", "RR", "ALL"), default="ALL")
    c_enc.add_argument("--samples", type=int, default=2)
    c_enc.add_argument("--yes", action="store_true")
    c_enc.set_defaults(func=_cmd_calibrate)

    c_imu = cal_sub.add_parser("imu")
    c_imu.add_argument("--duration-s", type=float, default=5.0)
    c_imu.add_argument("--yes", action="store_true")
    c_imu.set_defaults(func=_cmd_calibrate)

    c_geo = cal_sub.add_parser("geometry")
    c_geo.add_argument("--measured-distance-m", type=float, default=None)
    c_geo.add_argument("--turns", type=float, default=None)
    c_geo.add_argument("--yes", action="store_true")
    c_geo.set_defaults(func=_cmd_calibrate)

    c_inv = cal_sub.add_parser("invert")
    for w in ("fl", "fr", "rl", "rr"):
        c_inv.add_argument(f"--{w}", type=int, choices=(0, 1), default=None)
    c_inv.add_argument("--yes", action="store_true")
    c_inv.set_defaults(func=_cmd_calibrate)

    c_pid = cal_sub.add_parser("pid")
    c_pid.add_argument("--wheel", choices=("FL", "FR", "RL", "RR", "ALL"), default="FL")
    c_pid.add_argument("--target-rpm", type=float, default=40.0)
    c_pid.add_argument("--duration-ms", type=int, default=1500)
    c_pid.add_argument("--kp", type=float, default=None)
    c_pid.add_argument("--ki", type=float, default=None)
    c_pid.add_argument("--kd", type=float, default=None)
    c_pid.add_argument("--ff", type=float, default=None)
    c_pid.add_argument("--run-test", action="store_true")
    c_pid.add_argument("--confirm", action="store_true")
    c_pid.add_argument("--yes", action="store_true")
    c_pid.set_defaults(func=_cmd_calibrate)

    cfg = sub.add_parser("config")
    cfg_sub = cfg.add_subparsers(dest="cfg_cmd", required=True)
    for name in ("validate", "show", "sync-mcu"):
        sp = cfg_sub.add_parser(name)
        sp.set_defaults(func=_cmd_config)
    rb = cfg_sub.add_parser("rollback")
    rb.add_argument("backup_file")
    rb.set_defaults(func=_cmd_config)

    mp = sub.add_parser("map")
    mp_sub = mp.add_subparsers(dest="map_cmd", required=True)
    mp_sub.add_parser("list").set_defaults(func=_cmd_map)
    msv = mp_sub.add_parser("save")
    msv.add_argument("name")
    msv.set_defaults(func=_cmd_map)

    mis = sub.add_parser("mission")
    mis_sub = mis.add_subparsers(dest="mis_cmd", required=True)
    mc = mis_sub.add_parser("check")
    mc.add_argument("--allow-sim-draft", action="store_true")
    mc.set_defaults(func=_cmd_mission)
    for name in ("start", "abort", "reset", "status"):
        sp = mis_sub.add_parser(name)
        sp.add_argument("--confirm", action="store_true")
        sp.set_defaults(func=_cmd_mission)

    rec = sub.add_parser("record")
    rec_sub = rec.add_subparsers(dest="rec_cmd", required=True)
    rec_sub.add_parser("list").set_defaults(func=_cmd_record)
    rs = rec_sub.add_parser("start")
    rs.add_argument("--output", default=None)
    rs.add_argument("--duration-s", type=int, default=60)
    rs.set_defaults(func=_cmd_record)

    tui_p = sub.add_parser("tui")
    tui_p.set_defaults(func=_cmd_tui)

    return p


def main(argv: list[str] | None = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)
    return int(args.func(args))


if __name__ == "__main__":
    sys.exit(main())
