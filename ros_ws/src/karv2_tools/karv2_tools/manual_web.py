"""Small, fail-closed browser controller for supervised KarV2 manual driving.

The browser never talks to the MCU transport.  This module owns a single ROS
client and routes motion through ``karv2_base_node`` using its manual
SupervisorArm session and ``/karv2/cmd_vel_manual`` input.  It intentionally
keeps lifted-wheel bench demonstrations on the existing finite wheel-test
service.  Bench acknowledgement is an operator statement about the physical
setup; it never converts GPIO4 ``UNKNOWN`` telemetry into ``RELEASED_RUN`` and
never authorizes ground driving.
"""

from __future__ import annotations

import argparse
import json
import math
import secrets
import socket
import threading
import time
from http import HTTPStatus
from http.cookies import SimpleCookie
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any
from urllib.parse import urlsplit

from karv2_base.config_loader import ProfileValidationError, load_and_validate_robot_profile
from karv2_interfaces.msg import WheelCommand, WheelState
from karv2_interfaces.srv import McuWheelTest, SupervisorArm

from .ros_client import KarV2RosClient


WHEEL_DIRECTION_NAMES = {"forward", "reverse", "left", "right"}
STATE_NAMES = {
    int(WheelState.STATE_DISARMED): "DISARMED",
    int(WheelState.STATE_ARMED_IDLE): "ARMED_IDLE",
    int(WheelState.STATE_ACTIVE_DUTY): "ACTIVE_DUTY",
    int(WheelState.STATE_ACTIVE_RPM): "ACTIVE_RPM",
    int(WheelState.STATE_STOP_LATCHED): "STOP_LATCHED",
    int(WheelState.STATE_FAULT): "FAULT",
    int(WheelState.STATE_WHEEL_TEST): "WHEEL_TEST",
}
INHIBIT_NAMES = {
    int(WheelState.INHIBIT_UNKNOWN): "UNKNOWN",
    int(WheelState.INHIBIT_ASSERTED_STOP): "ASSERTED_STOP",
    int(WheelState.INHIBIT_RELEASED_RUN): "RELEASED_RUN",
}
GATE_REASON_NAMES = {
    0: "OK",
    1: "DISARMED",
    2: "MCU_OFFLINE",
    3: "MCU_NOT_READY",
    4: "MCU_FAULT",
    5: "STOP_LATCHED",
    10: "COMMAND_TIMEOUT",
    16: "PHYSICAL_INHIBIT_UNKNOWN",
}
BENCH_WHEELS = {"FL": 1, "FR": 2, "RL": 4, "RR": 8, "ALL": 15}
BENCH_DURATIONS_MS = (250, 500, 1000, 2000, 5000)
BENCH_DEFAULT_MAX_RPM = 75.0
BENCH_COMPLETION_MARGIN_S = 2.0
BENCH_RESULT_RUNNING = 1
BENCH_RESULT_COMPLETED = 2
BENCH_RESULT_CANCELLED = 3
BENCH_RESULT_FAULTED = 4
BENCH_RESULT_NAMES = {
    0: "NONE",
    1: "RUNNING",
    2: "COMPLETED",
    3: "CANCELLED",
    4: "FAULTED",
}


class ManualWebError(RuntimeError):
    """A bounded, operator-visible controller error."""

    def __init__(self, code: str, message: str, status: int = HTTPStatus.CONFLICT) -> None:
        super().__init__(message)
        self.code = code
        self.message = message
        self.status = int(status)


def _finite_number(value: Any, name: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(float(value)):
        raise ManualWebError("invalid_request", f"{name} must be a finite number", HTTPStatus.BAD_REQUEST)
    return float(value)


class ManualDriveAuthority:
    """One browser lease, one manual ROS session, and a host-side dead-man timer."""

    def __init__(
        self,
        ros_client: Any,
        *,
        max_duty_pct: int,
        max_linear_vel_mps: float,
        max_angular_vel_rad_s: float,
        clock: Any = time.monotonic,
        heartbeat_timeout_s: float = 1.2,
        command_timeout_s: float = 0.45,
        start_watchdog: bool = True,
    ) -> None:
        if not 1 <= int(max_duty_pct) <= 60:
            raise ValueError("max_duty_pct must be within the validated manual profile range")
        if not math.isfinite(float(max_linear_vel_mps)) or float(max_linear_vel_mps) <= 0.0:
            raise ValueError("max_linear_vel_mps must be positive and finite")
        if not math.isfinite(float(max_angular_vel_rad_s)) or float(max_angular_vel_rad_s) <= 0.0:
            raise ValueError("max_angular_vel_rad_s must be positive and finite")
        if heartbeat_timeout_s <= command_timeout_s or command_timeout_s <= 0.0:
            raise ValueError("heartbeat timeout must exceed the command timeout")

        self._ros = ros_client
        self.max_duty_pct = int(max_duty_pct)
        self.max_linear_vel_mps = float(max_linear_vel_mps)
        self.max_angular_vel_rad_s = float(max_angular_vel_rad_s)
        self._clock = clock
        self._heartbeat_timeout_s = float(heartbeat_timeout_s)
        self._command_timeout_s = float(command_timeout_s)
        self._lock = threading.RLock()
        self._owner: str | None = None
        self._armed = False
        self._holding = False
        self._direction: str | None = None
        self._last_heartbeat: float | None = None
        self._last_command: float | None = None
        self._last_failure: str | None = None
        self._bench_authorized = False
        self._bench_active = False
        self._bench_request: dict[str, Any] | None = None
        self._bench_started_at: float | None = None
        self._bench_service_accepted = False
        self._bench_completion = "IDLE"
        self._bench_last_result: dict[str, Any] | None = None
        self._bench_generation = 0
        self._bench_thread: threading.Thread | None = None
        self._closed = threading.Event()
        self._watchdog_thread: threading.Thread | None = None
        if start_watchdog:
            self._watchdog_thread = threading.Thread(
                target=self._watchdog_loop,
                name="karv2-manual-web-watchdog",
                daemon=True,
            )
            self._watchdog_thread.start()

    @staticmethod
    def _age(now: float, stamp: float | None) -> float | None:
        if stamp is None:
            return None
        return max(0.0, now - stamp)

    @staticmethod
    def _mcu_snapshot(snapshot: dict[str, Any]) -> tuple[Any | None, float | None]:
        status = snapshot.get("mcu_status")
        age = snapshot.get("mcu_age_s")
        return status, (float(age) if age is not None else None)

    @staticmethod
    def _inhibit_blocker(physical_inhibit: int) -> str | None:
        if physical_inhibit == int(WheelState.INHIBIT_RELEASED_RUN):
            return None
        if physical_inhibit == int(WheelState.INHIBIT_ASSERTED_STOP):
            return "Manual authority blocked: physical inhibit is ASSERTED_STOP. Release the independent motor-power inhibit, then re-arm deliberately."
        return (
            "Manual authority blocked: physical_inhibit is UNKNOWN. GPIO4 feedback is not verified/configured; "
            "the controller will not infer RELEASED_RUN or use a lifted-wheel bench test for ground driving."
        )

    def _snapshot(self) -> dict[str, Any]:
        try:
            value = self._ros.snapshot()
        except Exception as exc:
            return {"mcu_status": None, "mcu_age_s": None, "sup_status": None, "sup_age_s": None, "snapshot_error": str(exc)}
        return value if isinstance(value, dict) else {}

    def _claim_or_require_owner_locked(self, client_id: str, *, claim: bool = False) -> None:
        if not client_id:
            raise ManualWebError("invalid_client", "manual client identity is missing", HTTPStatus.BAD_REQUEST)
        if self._owner is None:
            if claim:
                self._owner = client_id
            return
        if self._owner != client_id:
            raise ManualWebError(
                "control_busy",
                "another browser currently owns manual control; wait for its heartbeat lease to expire or use STOP",
                HTTPStatus.CONFLICT,
            )

    def _preflight_locked(self) -> tuple[Any, dict[str, Any]]:
        snapshot = self._snapshot()
        status, age = self._mcu_snapshot(snapshot)
        if status is None or age is None or age > 1.0:
            raise ManualWebError(
                "mcu_offline",
                "MCU status is missing or stale; manual authority remains disabled",
                HTTPStatus.SERVICE_UNAVAILABLE,
            )
        physical_inhibit = int(getattr(status, "physical_inhibit", int(WheelState.INHIBIT_UNKNOWN)))
        blocker = self._inhibit_blocker(physical_inhibit)
        if blocker is not None:
            raise ManualWebError("physical_inhibit_blocked", blocker, HTTPStatus.CONFLICT)
        fault_flags = int(getattr(status, "fault_flags", 0))
        if fault_flags != 0:
            raise ManualWebError(
                "mcu_fault",
                f"MCU fault_flags=0x{fault_flags:x}; clear the fault deliberately before re-arming",
                HTTPStatus.CONFLICT,
            )
        state = int(getattr(status, "state", WheelState.STATE_DISARMED))
        if state == int(WheelState.STATE_STOP_LATCHED):
            raise ManualWebError(
                "stop_latched",
                "MCU STOP is latched; use Clear STOP latch, review the physical cutoff, then re-arm",
                HTTPStatus.CONFLICT,
            )
        if not bool(getattr(status, "motor_output_ready", False)):
            raise ManualWebError("mcu_not_ready", "MCU motor output is not ready", HTTPStatus.CONFLICT)
        return status, snapshot

    def _bench_preflight_locked(self) -> tuple[Any, dict[str, Any]]:
        """Check the finite MCU test path without weakening ground driving."""

        snapshot = self._snapshot()
        status, age = self._mcu_snapshot(snapshot)
        if status is None or age is None or age > 1.0:
            raise ManualWebError(
                "mcu_offline",
                "MCU status is missing or stale; bench demonstration remains disabled",
                HTTPStatus.SERVICE_UNAVAILABLE,
            )
        fault_flags = int(getattr(status, "fault_flags", 0))
        if fault_flags != 0:
            raise ManualWebError(
                "mcu_fault",
                f"MCU fault_flags=0x{fault_flags:x}; clear the fault deliberately before a bench demonstration",
                HTTPStatus.CONFLICT,
            )
        state = int(getattr(status, "state", WheelState.STATE_DISARMED))
        if state == int(WheelState.STATE_STOP_LATCHED):
            raise ManualWebError(
                "stop_latched",
                "MCU STOP is latched; clear it deliberately before a bench demonstration",
                HTTPStatus.CONFLICT,
            )
        if state != int(WheelState.STATE_DISARMED) or bool(getattr(status, "wheel_test_active", False)):
            raise ManualWebError(
                "mcu_busy",
                "MCU is not DISARMED; stop the current authority before a bench demonstration",
                HTTPStatus.CONFLICT,
            )
        if not bool(getattr(status, "motor_output_ready", False)):
            raise ManualWebError("mcu_not_ready", "MCU motor output is not ready", HTTPStatus.CONFLICT)
        if int(getattr(status, "physical_inhibit", int(WheelState.INHIBIT_UNKNOWN))) == int(WheelState.INHIBIT_ASSERTED_STOP):
            raise ManualWebError(
                "physical_inhibit_blocked",
                "Bench demonstration blocked: physical inhibit is ASSERTED_STOP",
                HTTPStatus.CONFLICT,
            )
        # UNKNOWN is intentionally permitted only here because this route is a
        # finite lifted-wheel service path and the operator separately confirms
        # the independent cutoff.  The status/UI still reports UNKNOWN.
        return status, snapshot

    @staticmethod
    def _bench_status_record(status: Any | None) -> dict[str, Any]:
        if status is None:
            return {
                "boot_id": None,
                "mcu_stamp_us": None,
                "state": None,
                "fault_flags": None,
                "wheel_test_active": None,
                "wheel_test_last_result": None,
            }
        result = int(getattr(status, "wheel_test_last_result", 0))
        return {
            "boot_id": int(getattr(status, "boot_id", 0)),
            "mcu_stamp_us": int(getattr(status, "mcu_stamp_us", 0)),
            "state": int(getattr(status, "state", WheelState.STATE_DISARMED)),
            "fault_flags": int(getattr(status, "fault_flags", 0)),
            "wheel_test_active": bool(getattr(status, "wheel_test_active", False)),
            "wheel_test_last_result": result,
            "wheel_test_last_result_name": BENCH_RESULT_NAMES.get(result, f"UNKNOWN_{result}"),
        }

    def _finish_bench_locked(
        self,
        generation: int,
        completion_result: str,
        *,
        status: Any | None = None,
        detail: str = "",
    ) -> None:
        if generation != self._bench_generation:
            return
        self._bench_active = False
        self._bench_authorized = False
        self._bench_completion = completion_result
        self._bench_last_result = {
            "completion_result": completion_result,
            "detail": detail,
            "request": dict(self._bench_request) if self._bench_request is not None else None,
            **self._bench_status_record(status),
            "finished_at": self._clock(),
        }
        self._bench_started_at = None
        self._owner = None

    def _stop_latched_locked(self, reason: str, *, bench_completion: str = "STOP_LATCHED") -> dict[str, Any]:
        if self._bench_active or self._bench_authorized:
            self._bench_generation += 1
            self._bench_active = False
            self._bench_authorized = False
            self._bench_completion = bench_completion
            self._bench_last_result = {
                "completion_result": bench_completion,
                "detail": reason,
                "request": dict(self._bench_request) if self._bench_request is not None else None,
                "finished_at": self._clock(),
            }
            self._bench_started_at = None
        self._armed = False
        self._holding = False
        self._direction = None
        self._owner = None
        self._last_failure = reason
        try:
            result = self._ros.stop_all(abort_mission=False)
        except Exception as exc:
            result = {"exception": str(exc)}
        return {"accepted": bool(result.get("mcu_stop") or result.get("supervisor_stop")), "reason": reason, "result": result}

    def status(self, client_id: str = "") -> dict[str, Any]:
        now = self._clock()
        with self._lock:
            snapshot = self._snapshot()
            mcu, mcu_age = self._mcu_snapshot(snapshot)
            sup = snapshot.get("sup_status")
            sup_age = snapshot.get("sup_age_s")
            physical = int(getattr(mcu, "physical_inhibit", int(WheelState.INHIBIT_UNKNOWN))) if mcu else int(WheelState.INHIBIT_UNKNOWN)
            fault_flags = int(getattr(mcu, "fault_flags", 0)) if mcu else None
            state = int(getattr(mcu, "state", int(WheelState.STATE_DISARMED))) if mcu else None
            gate_reason = int(getattr(sup, "gate_reason", 1)) if sup else None
            blocker = self._inhibit_blocker(physical)
            if mcu is None or mcu_age is None or mcu_age > 1.0:
                blocker = "MCU status is missing or stale; motion remains disabled."
            elif fault_flags not in (None, 0):
                blocker = f"MCU fault_flags=0x{fault_flags:x}; clear the fault deliberately."
            elif state == int(WheelState.STATE_STOP_LATCHED):
                blocker = "MCU STOP latch is active; clear it deliberately before re-arming."
            return {
                "ok": mcu is not None and mcu_age is not None and mcu_age <= 1.0,
                "mcu": {
                    "connected": mcu is not None and mcu_age is not None and mcu_age <= 1.0,
                    "age_s": mcu_age,
                    "state": state,
                    "state_name": STATE_NAMES.get(state, f"UNKNOWN_{state}" if state is not None else "OFFLINE"),
                    "fault_flags": fault_flags,
                    "fault_hex": f"0x{fault_flags:x}" if fault_flags is not None else None,
                    "motor_output_ready": bool(getattr(mcu, "motor_output_ready", False)) if mcu else False,
                    "boot_id": int(getattr(mcu, "boot_id", 0)) if mcu else None,
                    "last_cmd_age_ms": int(getattr(mcu, "last_cmd_age_ms", 0)) if mcu else None,
                    "wheel_test_active": bool(getattr(mcu, "wheel_test_active", False)) if mcu else False,
                    "wheel_test_last_result": int(getattr(mcu, "wheel_test_last_result", 0)) if mcu else None,
                    "wheel_test_last_result_name": (
                        BENCH_RESULT_NAMES.get(int(getattr(mcu, "wheel_test_last_result", 0)), "UNKNOWN")
                        if mcu else None
                    ),
                },
                "supervisor": {
                    "connected": sup is not None and sup_age is not None and float(sup_age) <= 1.0,
                    "age_s": float(sup_age) if sup_age is not None else None,
                    "armed": bool(getattr(sup, "armed", False)) if sup else False,
                    "gate_reason": gate_reason,
                    "gate_reason_name": GATE_REASON_NAMES.get(gate_reason, f"UNKNOWN_{gate_reason}" if gate_reason is not None else "OFFLINE"),
                },
                "physical_inhibit": {
                    "value": physical,
                    "name": INHIBIT_NAMES.get(physical, f"UNKNOWN_{physical}"),
                    "verified_released": physical == int(WheelState.INHIBIT_RELEASED_RUN),
                    "blocker": blocker,
                },
                "manual": {
                    "armed": self._armed,
                    "holding": self._holding,
                    "direction": self._direction,
                    "owner": self._owner == client_id if client_id else False,
                    "max_duty_pct": self.max_duty_pct,
                    "last_heartbeat_age_s": self._age(now, self._last_heartbeat),
                    "last_command_age_s": self._age(now, self._last_command),
                    "last_failure": self._last_failure,
                    "path": "karv2_base SupervisorArm + /karv2/cmd_vel_manual",
                },
                "bench": {
                    "authorized": self._bench_authorized,
                    "active": self._bench_active,
                    "service_accepted": self._bench_service_accepted,
                    "completion_result": self._bench_completion,
                    "request": dict(self._bench_request) if self._bench_request is not None else None,
                    "started_age_s": self._age(now, self._bench_started_at),
                    "last_result": dict(self._bench_last_result) if self._bench_last_result is not None else None,
                    "allowed_durations_ms": list(BENCH_DURATIONS_MS),
                    "physical_inhibit_note": (
                        "Operator acknowledgement is not GPIO4 telemetry; UNKNOWN remains UNKNOWN and "
                        "does not authorize ground driving."
                    ),
                },
                "limits": {
                    "max_duty_pct": self.max_duty_pct,
                    "max_linear_vel_mps": self.max_linear_vel_mps,
                    "max_angular_vel_rad_s": self.max_angular_vel_rad_s,
                },
            }

    def heartbeat(self, client_id: str) -> dict[str, Any]:
        with self._lock:
            self._claim_or_require_owner_locked(client_id)
            self._last_heartbeat = self._clock()
            return self.status(client_id)

    def bench_authorize(self, client_id: str, lifted_chassis: Any, cutoff_verified: Any) -> dict[str, Any]:
        """Authorize one lifted-chassis demonstration without changing MCU telemetry."""

        if lifted_chassis is not True or cutoff_verified is not True:
            raise ManualWebError(
                "bench_ack_required",
                "Confirm both that the chassis is securely lifted and that the independent motor-power cutoff is verified",
                HTTPStatus.BAD_REQUEST,
            )
        with self._lock:
            if self._armed:
                raise ManualWebError(
                    "manual_active",
                    "Disable manual ground-driving authority before authorizing a bench demonstration",
                    HTTPStatus.CONFLICT,
                )
            if self._bench_active:
                raise ManualWebError("bench_active", "A bench demonstration is already running", HTTPStatus.CONFLICT)
            self._bench_preflight_locked()
            self._claim_or_require_owner_locked(client_id, claim=True)
            self._bench_generation += 1
            self._bench_authorized = True
            self._bench_active = False
            self._bench_service_accepted = False
            self._bench_completion = "AUTHORIZED"
            self._bench_request = None
            self._bench_started_at = None
            self._bench_last_result = None
            self._last_heartbeat = self._clock()
            return {
                "accepted": True,
                "warning": (
                    "Bench acknowledgement is valid only for a securely lifted chassis with an independently "
                    "verified motor-power cutoff; GPIO4 remains telemetry and UNKNOWN is not RELEASED_RUN."
                ),
                "status": self.status(client_id),
            }

    def bench_start(
        self,
        client_id: str,
        wheel: Any,
        mode: Any,
        value: Any,
        duration_ms: Any,
    ) -> dict[str, Any]:
        wheel_name = str(wheel).strip().upper()
        if wheel_name not in BENCH_WHEELS:
            raise ManualWebError("invalid_wheel", "wheel must be FL, FR, RL, RR, or ALL", HTTPStatus.BAD_REQUEST)
        mode_name = str(mode).strip().upper()
        if mode_name not in {"DUTY", "RPM"}:
            raise ManualWebError("invalid_mode", "mode must be DUTY or RPM", HTTPStatus.BAD_REQUEST)
        duration_number = _finite_number(duration_ms, "duration_ms")
        if not duration_number.is_integer() or int(duration_number) not in BENCH_DURATIONS_MS:
            allowed = ", ".join(str(item) for item in BENCH_DURATIONS_MS)
            raise ManualWebError("invalid_duration", f"duration_ms must be one of {allowed}", HTTPStatus.BAD_REQUEST)
        requested_value = _finite_number(value, "value")

        with self._lock:
            self._claim_or_require_owner_locked(client_id)
            if self._armed:
                raise ManualWebError(
                    "manual_active",
                    "Manual ground-driving authority is active; stop/disarm it before a bench demonstration",
                    HTTPStatus.CONFLICT,
                )
            if self._bench_active:
                raise ManualWebError("bench_active", "A bench demonstration is already running", HTTPStatus.CONFLICT)
            if not self._bench_authorized:
                raise ManualWebError(
                    "bench_not_authorized",
                    "Authorize the securely lifted chassis and independent motor-power cutoff before starting a test",
                    HTTPStatus.CONFLICT,
                )
            status, _ = self._bench_preflight_locked()
            duty_pct = 0
            target_rpm = 0.0
            if mode_name == "DUTY":
                if not requested_value.is_integer() or requested_value < -100.0 or requested_value > 100.0:
                    raise ManualWebError("invalid_duty", "duty value must be an integer between -100 and 100", HTTPStatus.BAD_REQUEST)
                duty_pct = int(requested_value)
            else:
                max_rpm = float(getattr(status, "max_rpm", BENCH_DEFAULT_MAX_RPM))
                if not math.isfinite(max_rpm) or max_rpm <= 0.0:
                    max_rpm = BENCH_DEFAULT_MAX_RPM
                if abs(requested_value) < 1.0 or abs(requested_value) > max_rpm:
                    raise ManualWebError(
                        "invalid_rpm",
                        f"RPM value must have magnitude 1 to {max_rpm:g}",
                        HTTPStatus.BAD_REQUEST,
                    )
                target_rpm = float(requested_value)

            baseline_boot_id = int(getattr(status, "boot_id", 0))
            baseline_stamp_us = int(getattr(status, "mcu_stamp_us", 0))
            mode_code = McuWheelTest.Request.TEST_MODE_DUTY if mode_name == "DUTY" else McuWheelTest.Request.TEST_MODE_RPM
            duration = int(duration_number)
            response = self._ros.wheel_test(
                wheel_mask=BENCH_WHEELS[wheel_name],
                mode=mode_code,
                duty_pct=duty_pct,
                target_rpm=target_rpm,
                duration_ms=duration,
                cancel=False,
            )
            if response is None:
                self._stop_latched_locked("bench motor-test service timed out", bench_completion="SERVICE_TIMEOUT")
                raise ManualWebError(
                    "bench_unavailable",
                    "Finite motor-test service timed out; STOP latch requested",
                    HTTPStatus.SERVICE_UNAVAILABLE,
                )
            if not bool(getattr(response, "accepted", False)):
                reason = int(getattr(response, "reject_reason", 0))
                self._finish_bench_locked(
                    self._bench_generation,
                    "REJECTED",
                    status=status,
                    detail=f"reject_reason={reason}",
                )
                raise ManualWebError(
                    "bench_rejected",
                    f"Finite motor-test rejected (reason={reason})",
                    HTTPStatus.CONFLICT,
                )

            self._bench_request = {
                "requested_wheel": wheel_name,
                "wheel_mask": BENCH_WHEELS[wheel_name],
                "mode": mode_name,
                "duty_pct": duty_pct,
                "target_rpm": target_rpm,
                "duration_ms": duration,
                "baseline_boot_id": baseline_boot_id,
                "baseline_mcu_stamp_us": baseline_stamp_us,
                "service_state": int(getattr(response, "state", WheelState.STATE_WHEEL_TEST)),
            }
            self._bench_generation += 1
            generation = self._bench_generation
            self._bench_authorized = False
            self._bench_active = True
            self._bench_service_accepted = True
            self._bench_completion = "WAITING_FOR_COMPLETION"
            self._bench_started_at = self._clock()
            self._last_heartbeat = self._clock()
            thread = threading.Thread(
                target=self._wait_bench_completion,
                args=(
                    generation,
                    baseline_boot_id,
                    baseline_stamp_us,
                    duration,
                    int(getattr(response, "state", WheelState.STATE_WHEEL_TEST)) == int(WheelState.STATE_WHEEL_TEST),
                ),
                name="karv2-manual-web-bench-wait",
                daemon=True,
            )
            self._bench_thread = thread
            thread.start()
            return {
                "accepted": True,
                "service_accepted": True,
                "completion_result": self._bench_completion,
                "request": dict(self._bench_request),
                "status": self.status(client_id),
            }

    def _wait_bench_completion(
        self,
        generation: int,
        expected_boot_id: int,
        request_status_stamp_us: int,
        duration_ms: int,
        initially_running: bool,
    ) -> None:
        deadline = time.monotonic() + (float(duration_ms) / 1000.0) + BENCH_COMPLETION_MARGIN_S
        seen_running = initially_running
        while time.monotonic() < deadline and not self._closed.is_set():
            with self._lock:
                if generation != self._bench_generation or not self._bench_active:
                    return
                snapshot = self._snapshot()
                status, age = self._mcu_snapshot(snapshot)
                if status is not None and age is not None and float(age) <= 1.0:
                    current_boot_id = int(getattr(status, "boot_id", 0))
                    current_stamp_us = int(getattr(status, "mcu_stamp_us", 0))
                    if expected_boot_id and current_boot_id != expected_boot_id:
                        self._stop_latched_locked(
                            "bench MCU reboot detected",
                            bench_completion="MCU_REBOOT_DETECTED",
                        )
                        return
                    if current_stamp_us > request_status_stamp_us:
                        result_code = int(getattr(status, "wheel_test_last_result", 0))
                        if (
                            result_code == BENCH_RESULT_RUNNING
                            or bool(getattr(status, "wheel_test_active", False))
                            or int(getattr(status, "state", WheelState.STATE_DISARMED)) == int(WheelState.STATE_WHEEL_TEST)
                        ):
                            seen_running = True
                        if int(getattr(status, "fault_flags", 0)) != 0 or result_code == BENCH_RESULT_FAULTED:
                            self._finish_bench_locked(generation, "FAULTED", status=status, detail="MCU fault or test result faulted")
                            return
                        if result_code == BENCH_RESULT_CANCELLED:
                            self._finish_bench_locked(generation, "CANCELLED", status=status, detail="MCU reported cancellation")
                            return
                        if (
                            result_code == BENCH_RESULT_COMPLETED
                            and not bool(getattr(status, "wheel_test_active", False))
                            and int(getattr(status, "state", WheelState.STATE_DISARMED)) == int(WheelState.STATE_DISARMED)
                            and seen_running
                        ):
                            self._finish_bench_locked(generation, "COMPLETED", status=status)
                            return
            time.sleep(0.05)

        with self._lock:
            if generation == self._bench_generation and self._bench_active:
                self._stop_latched_locked(
                    "bench completion was not observed before the bounded deadline",
                    bench_completion="COMPLETION_TIMEOUT",
                )

    def bench_cancel(self, client_id: str) -> dict[str, Any]:
        with self._lock:
            self._claim_or_require_owner_locked(client_id)
            if not self._bench_active:
                if self._bench_authorized:
                    self._bench_generation += 1
                    self._bench_authorized = False
                    self._bench_completion = "CANCELLED"
                    self._bench_last_result = {
                        "completion_result": "CANCELLED",
                        "detail": "bench authorization cancelled before service start",
                        "request": None,
                        "finished_at": self._clock(),
                    }
                    self._owner = None
                return {"accepted": True, "already_inactive": True, "status": self.status(client_id)}

            generation = self._bench_generation
            response = self._ros.wheel_test(
                wheel_mask=0,
                mode=McuWheelTest.Request.TEST_MODE_DUTY,
                duty_pct=0,
                target_rpm=0.0,
                duration_ms=50,
                cancel=True,
            )
            if response is None or not bool(getattr(response, "accepted", False)):
                self._stop_latched_locked(
                    "bench cancellation was not acknowledged",
                    bench_completion="CANCEL_FAILED_STOP_LATCHED",
                )
                raise ManualWebError(
                    "bench_cancel_failed",
                    "Bench cancellation was not acknowledged; STOP latch requested",
                    HTTPStatus.SERVICE_UNAVAILABLE,
                )
            status, _ = self._mcu_snapshot(self._snapshot())
            self._finish_bench_locked(generation, "CANCELLED", status=status, detail="operator cancellation acknowledged")
            return {
                "accepted": True,
                "service_accepted": True,
                "completion_result": "CANCELLED",
                "status": self.status(client_id),
            }

    def arm(self, client_id: str) -> dict[str, Any]:
        with self._lock:
            self._claim_or_require_owner_locked(client_id)
            if self._bench_active or self._bench_authorized:
                raise ManualWebError(
                    "bench_active",
                    "Finish or cancel the bench demonstration before enabling manual ground driving",
                    HTTPStatus.CONFLICT,
                )
            status, _ = self._preflight_locked()
            if self._armed:
                self._last_heartbeat = self._clock()
                return {"accepted": True, "already_armed": True, "status": self.status(client_id)}
            response = self._ros.supervisor_arm(
                action=SupervisorArm.Request.ACTION_ARM_BENCH_DUTY,
                owner_id=WheelCommand.OWNER_MANUAL_BENCH,
                max_duty_pct=self.max_duty_pct,
                max_rpm=75.0,
            )
            if response is None:
                raise ManualWebError("supervisor_unavailable", "manual supervisor arm service timed out", HTTPStatus.SERVICE_UNAVAILABLE)
            if not bool(response.accepted):
                reason = int(getattr(response, "gate_reason", 0))
                raise ManualWebError(
                    "arm_rejected",
                    f"manual arm rejected by supervisor (gate_reason={reason}: {GATE_REASON_NAMES.get(reason, 'MCU_REJECTED')})",
                    HTTPStatus.CONFLICT,
                )
            self._owner = client_id
            self._armed = True
            self._holding = False
            self._direction = None
            self._last_heartbeat = self._clock()
            self._last_command = None
            self._last_failure = None
            return {"accepted": True, "session_id": int(getattr(response, "session_id", 0)), "status": self.status(client_id)}

    def drive(self, client_id: str, direction: str, speed_pct: Any) -> dict[str, Any]:
        direction = str(direction).strip().lower()
        if direction not in WHEEL_DIRECTION_NAMES:
            raise ManualWebError("invalid_direction", "direction must be forward, reverse, left, or right", HTTPStatus.BAD_REQUEST)
        speed = _finite_number(speed_pct, "speed_pct")
        if speed < 0.0 or speed > 100.0:
            raise ManualWebError("invalid_speed", "speed_pct must be between 0 and 100", HTTPStatus.BAD_REQUEST)

        with self._lock:
            self._claim_or_require_owner_locked(client_id)
            if self._bench_active or self._bench_authorized:
                raise ManualWebError(
                    "bench_active",
                    "Finish or cancel the bench demonstration before using ground-driving controls",
                    HTTPStatus.CONFLICT,
                )
            if not self._armed:
                raise ManualWebError("not_armed", "enable manual control before holding a drive direction", HTTPStatus.CONFLICT)
            try:
                self._preflight_locked()
            except ManualWebError as exc:
                self._stop_latched_locked(exc.message)
                raise
            fraction = speed / 100.0
            linear = 0.0
            angular = 0.0
            if direction == "forward":
                linear = fraction * self.max_linear_vel_mps
            elif direction == "reverse":
                linear = -fraction * self.max_linear_vel_mps
            elif direction == "left":
                angular = fraction * self.max_angular_vel_rad_s
            else:
                angular = -fraction * self.max_angular_vel_rad_s
            try:
                self._ros.publish_manual_twist(linear_x_mps=linear, angular_z_rad_s=angular)
            except Exception as exc:
                self._stop_latched_locked(f"manual command publish failed: {exc}")
                raise ManualWebError("command_failed", "manual command could not be published; STOP latch requested", HTTPStatus.SERVICE_UNAVAILABLE)
            now = self._clock()
            self._holding = True
            self._direction = direction
            self._last_heartbeat = now
            self._last_command = now
            return {"accepted": True, "direction": direction, "speed_pct": speed, "linear_x_mps": linear, "angular_z_rad_s": angular, "status": self.status(client_id)}

    def release(self, client_id: str) -> dict[str, Any]:
        with self._lock:
            self._claim_or_require_owner_locked(client_id)
            if self._owner is None or not self._armed:
                return {"accepted": True, "already_released": True, "status": self.status(client_id)}
            try:
                # Release is the normal dead-man transition: publish an
                # immediate zero and keep the deliberately-established manual
                # session in ARMED_IDLE so the next explicit hold can start
                # from zero.  Connection/command timeout and the large STOP
                # control use the separate latched-stop path below.
                self._ros.publish_manual_twist(linear_x_mps=0.0, angular_z_rad_s=0.0)
            except Exception as exc:
                self._stop_latched_locked(f"manual release failed: {exc}")
                raise ManualWebError("release_failed", "release failed; STOP latch requested", HTTPStatus.SERVICE_UNAVAILABLE)
            self._holding = False
            self._direction = None
            self._last_command = None
            return {"accepted": True, "status": self.status(client_id)}

    def stop(self, reason: str = "operator STOP") -> dict[str, Any]:
        with self._lock:
            result = self._stop_latched_locked(reason)
            return {"accepted": bool(result["accepted"]), "reason": reason, "status": self.status("")}

    def clear(self, client_id: str) -> dict[str, Any]:
        with self._lock:
            self._claim_or_require_owner_locked(client_id)
            try:
                response = self._ros.clear_stop_and_fault()
            except Exception as exc:
                raise ManualWebError("clear_failed", f"clear STOP/fault failed: {exc}", HTTPStatus.SERVICE_UNAVAILABLE) from exc
            if response is None or not bool(getattr(response, "accepted", False)):
                raise ManualWebError("clear_failed", "MCU clear STOP/fault request was not acknowledged", HTTPStatus.CONFLICT)
            self._last_failure = None
            return {"accepted": True, "status": self.status(client_id)}

    def watchdog_tick(self) -> bool:
        """Stop and latch once when the hold command or browser heartbeat expires."""

        with self._lock:
            if self._bench_active:
                now = self._clock()
                heartbeat_age = self._age(now, self._last_heartbeat)
                if heartbeat_age is not None and heartbeat_age > self._heartbeat_timeout_s:
                    self._stop_latched_locked("browser heartbeat timeout during bench demonstration")
                    return True
                return False
            if not self._armed:
                return False
            now = self._clock()
            heartbeat_age = self._age(now, self._last_heartbeat)
            command_age = self._age(now, self._last_command)
            if heartbeat_age is not None and heartbeat_age > self._heartbeat_timeout_s:
                self._stop_latched_locked("browser heartbeat timeout")
                return True
            if self._holding and command_age is not None and command_age > self._command_timeout_s:
                self._stop_latched_locked("manual command timeout")
                return True
            return False

    def _watchdog_loop(self) -> None:
        while not self._closed.wait(0.10):
            try:
                self.watchdog_tick()
            except Exception:
                # A safety thread must remain alive even if a diagnostic
                # snapshot is malformed; the next tick retries the stop path.
                continue

    def close(self) -> None:
        self._closed.set()
        if self._watchdog_thread is not None:
            self._watchdog_thread.join(timeout=1.0)
        with self._lock:
            if self._armed or self._bench_active:
                self._stop_latched_locked("manual web server shutdown")
            elif self._bench_authorized:
                self._bench_generation += 1
                self._bench_authorized = False
                self._bench_completion = "STOP_LATCHED"
                self._owner = None


class _ManualHTTPServer(ThreadingHTTPServer):
    daemon_threads = True
    allow_reuse_address = True

    def __init__(self, server_address: tuple[str, int], authority: ManualDriveAuthority) -> None:
        self.authority = authority
        super().__init__(server_address, _ManualRequestHandler)


class _ManualRequestHandler(BaseHTTPRequestHandler):
    server: _ManualHTTPServer
    protocol_version = "HTTP/1.1"

    def log_message(self, fmt: str, *args: Any) -> None:
        # Keep the terminal useful for operator events without logging cookies
        # or request bodies.
        print(f"[manual-web] {self.address_string()} {fmt % args}")

    def _client_id(self) -> tuple[str, bool]:
        cookies = SimpleCookie(self.headers.get("Cookie", ""))
        raw = cookies.get("karv2_manual_client")
        if raw is not None and raw.value:
            return raw.value, False
        return secrets.token_urlsafe(18), True

    def _send_bytes(self, payload: bytes, content_type: str, status: int = HTTPStatus.OK, *, set_cookie: str | None = None) -> None:
        self.send_response(int(status))
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(payload)))
        self.send_header("Cache-Control", "no-store")
        if set_cookie is not None:
            self.send_header("Set-Cookie", set_cookie)
        self.end_headers()
        self.wfile.write(payload)

    def _send_json(self, value: dict[str, Any], status: int = HTTPStatus.OK, *, new_cookie: bool = False, client_id: str = "") -> None:
        cookie = f"karv2_manual_client={client_id}; Max-Age=86400; Path=/; SameSite=Strict" if new_cookie else None
        self._send_bytes(json.dumps(value, separators=(",", ":")).encode("utf-8"), "application/json; charset=utf-8", status, set_cookie=cookie)

    def _read_json(self) -> dict[str, Any]:
        length = int(self.headers.get("Content-Length", "0"))
        if length < 0 or length > 8192:
            raise ManualWebError("request_too_large", "request body is too large", HTTPStatus.REQUEST_ENTITY_TOO_LARGE)
        body = self.rfile.read(length) if length else b"{}"
        try:
            parsed = json.loads(body.decode("utf-8"))
        except (UnicodeDecodeError, json.JSONDecodeError) as exc:
            raise ManualWebError("invalid_json", "request body must be JSON", HTTPStatus.BAD_REQUEST) from exc
        if not isinstance(parsed, dict):
            raise ManualWebError("invalid_json", "request body must be a JSON object", HTTPStatus.BAD_REQUEST)
        return parsed

    def _dispatch(self, operation: str, body: dict[str, Any], client_id: str) -> dict[str, Any]:
        authority = self.server.authority
        if operation == "heartbeat":
            return authority.heartbeat(client_id)
        if operation == "arm":
            return authority.arm(client_id)
        if operation == "drive":
            return authority.drive(client_id, body.get("direction", ""), body.get("speed_pct", 0))
        if operation == "release":
            return authority.release(client_id)
        if operation == "stop":
            return authority.stop("operator STOP")
        if operation == "clear":
            return authority.clear(client_id)
        if operation == "bench_authorize":
            return authority.bench_authorize(client_id, body.get("lifted_chassis"), body.get("cutoff_verified"))
        if operation == "bench_start":
            return authority.bench_start(
                client_id,
                body.get("wheel", ""),
                body.get("mode", ""),
                body.get("value"),
                body.get("duration_ms"),
            )
        if operation == "bench_cancel":
            return authority.bench_cancel(client_id)
        raise ManualWebError("not_found", "unknown manual-web endpoint", HTTPStatus.NOT_FOUND)

    def do_GET(self) -> None:  # noqa: N802
        client_id, new_cookie = self._client_id()
        path = urlsplit(self.path).path
        if path == "/":
            try:
                html_path = Path(__file__).with_name("static") / "manual.html"
                payload = html_path.read_bytes()
            except OSError as exc:
                self._send_json({"ok": False, "error": {"code": "ui_missing", "message": str(exc)}}, HTTPStatus.INTERNAL_SERVER_ERROR, new_cookie=new_cookie, client_id=client_id)
                return
            self._send_bytes(payload, "text/html; charset=utf-8", set_cookie=(f"karv2_manual_client={client_id}; Max-Age=86400; Path=/; SameSite=Strict" if new_cookie else None))
            return
        if path == "/api/status":
            self._send_json({"ok": True, "status": self.server.authority.status(client_id)}, new_cookie=new_cookie, client_id=client_id)
            return
        if path == "/healthz":
            self._send_json({"ok": True, "service": "karv2-manual-web"}, new_cookie=new_cookie, client_id=client_id)
            return
        self._send_json({"ok": False, "error": {"code": "not_found", "message": "not found"}}, HTTPStatus.NOT_FOUND, new_cookie=new_cookie, client_id=client_id)

    def do_POST(self) -> None:  # noqa: N802
        client_id, new_cookie = self._client_id()
        path = urlsplit(self.path).path
        routes = {
            "/api/heartbeat": "heartbeat",
            "/api/arm": "arm",
            "/api/drive": "drive",
            "/api/release": "release",
            "/api/stop": "stop",
            "/api/clear": "clear",
            "/api/bench/authorize": "bench_authorize",
            "/api/bench/start": "bench_start",
            "/api/bench/cancel": "bench_cancel",
        }
        try:
            operation = routes.get(path)
            if operation is None:
                raise ManualWebError("not_found", "not found", HTTPStatus.NOT_FOUND)
            body = self._read_json()
            result = self._dispatch(operation, body, client_id)
            self._send_json({"ok": True, "result": result}, new_cookie=new_cookie, client_id=client_id)
        except ManualWebError as exc:
            self._send_json(
                {"ok": False, "error": {"code": exc.code, "message": exc.message}},
                exc.status,
                new_cookie=new_cookie,
                client_id=client_id,
            )
        except Exception as exc:  # pragma: no cover - defensive HTTP boundary
            self._send_json(
                {"ok": False, "error": {"code": "internal_error", "message": str(exc)}},
                HTTPStatus.INTERNAL_SERVER_ERROR,
                new_cookie=new_cookie,
                client_id=client_id,
            )


def _default_profile_path() -> Path:
    import os

    root = os.environ.get("KARV2_REPO_ROOT")
    if root:
        candidate = Path(root) / "config" / "robot_profile.yaml"
        if candidate.is_file():
            return candidate
    cwd_candidate = Path.cwd() / "config" / "robot_profile.yaml"
    if cwd_candidate.is_file():
        return cwd_candidate
    return Path(__file__).resolve().parents[4] / "config" / "robot_profile.yaml"


def main(args: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Minimal KarV2 supervised manual drive web controller")
    parser.add_argument("--bind", default="127.0.0.1", help="HTTP bind address; use 0.0.0.0 only on a trusted local network")
    parser.add_argument("--port", type=int, default=8080)
    parser.add_argument("--robot-profile", type=Path, default=None)
    parsed = parser.parse_args(args)
    if not 1 <= parsed.port <= 65535:
        parser.error("--port must be between 1 and 65535")

    profile_path = parsed.robot_profile or _default_profile_path()
    try:
        _, profile = load_and_validate_robot_profile(profile_path)
    except (OSError, ProfileValidationError, ValueError) as exc:
        parser.error(f"robot profile validation failed: {exc}")

    ros = KarV2RosClient()
    authority = ManualDriveAuthority(
        ros,
        max_duty_pct=profile.max_duty_pct,
        max_linear_vel_mps=profile.max_linear_vel_mps,
        max_angular_vel_rad_s=profile.max_angular_vel_rad_s,
    )
    try:
        server = _ManualHTTPServer((parsed.bind, parsed.port), authority)
    except OSError:
        authority.close()
        ros.close(release_manual_motion=False)
        raise

    display_host = "localhost" if parsed.bind in {"127.0.0.1", "localhost"} else f"{socket.gethostname()}.local"
    print(f"KarV2 manual web: http://{display_host}:{parsed.port}")
    print("Ground path: SupervisorArm(MANUAL_BENCH) -> /karv2/cmd_vel_manual -> karv2_base -> MCU")
    print("Bench path: acknowledged lifted-chassis request -> /karv2/mcu/wheel_test (finite only)")
    print("Safety: hold-to-run, command timeout, browser heartbeat timeout, STOP latch; GPIO4 UNKNOWN blocks ground driving")
    try:
        server.serve_forever(poll_interval=0.20)
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()
        authority.close()
        ros.close(release_manual_motion=False)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
