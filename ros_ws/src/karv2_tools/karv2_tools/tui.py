"""Textual terminal calibration, bench test, and mission operations TUI for KarV2."""

from __future__ import annotations

import signal
import sys
import threading
from pathlib import Path
from typing import Callable

from textual.app import App, ComposeResult
from textual.containers import Horizontal
from textual.widgets import Button, Footer, Header, Static, TabbedContent, TabPane

from karv2_base.config_loader import load_and_validate_robot_profile, validate_mission_profile
from karv2_interfaces.srv import McuWheelTest, MissionCommand

from .ros_client import KarV2RosClient


class KarV2TuiApp(App):
    """Operator terminal UI (releases manual/bench tests on exit; leaves autonomy intact)."""

    TITLE = "KarV2-Autonomous Operations & Calibration TUI"
    BINDINGS = [
        ("ctrl+x", "emergency_stop", "STOP / Disarm"),
        ("r", "reload_profiles", "Reload YAML"),
        ("q", "quit", "Quit"),
    ]

    def __init__(self, *, robot_profile: Path, mission_profile: Path) -> None:
        super().__init__()
        self.robot_profile = robot_profile
        self.mission_profile = mission_profile
        self.ros_cli: KarV2RosClient | None = None
        self._cached_cal_text: str = ""

    def compose(self) -> ComposeResult:
        yield Header()
        with TabbedContent():
            with TabPane("Status & Doctor", id="tab_status"):
                yield Static("Loading telemetry...", id="status_view")
                with Horizontal():
                    yield Button("EMERGENCY STOP (Ctrl+X)", id="btn_stop_top", variant="error")
                    yield Button("Clear STOP / Fault Latch", id="btn_clear_latch", variant="warning")
                yield Static("", id="status_log")
            with TabPane("Raw Sensors", id="tab_sensors"):
                yield Static("Waiting for /karv2/mcu/wheel_state, /karv2/mcu/imu, /scan...", id="sensor_view")
            with TabPane("Motor Bench Test", id="tab_motor"):
                yield Static("DISARMED by default. Wheels MUST be lifted/secured before finite wheel test.")
                with Horizontal():
                    yield Button("Test FL (20%, 500ms)", id="btn_fl")
                    yield Button("Test FR (20%, 500ms)", id="btn_fr")
                    yield Button("Test RL (20%, 500ms)", id="btn_rl")
                    yield Button("Test RR (20%, 500ms)", id="btn_rr")
                yield Button("CANCEL / STOP ALL", id="btn_motor_cancel", variant="error")
                yield Static("", id="motor_log")
            with TabPane("Calibration & Config", id="tab_cal"):
                yield Static("Profile calibration status (use CLI `karv2 calibrate` for guided encoder/geometry/PID):")
                yield Static("", id="cal_view")
                yield Button("Reload YAML Profiles (r)", id="btn_reload_cfg")
            with TabPane("Mission", id="tab_mission"):
                yield Static("", id="mission_view")
                with Horizontal():
                    yield Button("Start Mission", id="btn_mis_start", variant="success")
                    yield Button("Abort Mission", id="btn_mis_abort", variant="error")
                    yield Button("Reset Mission", id="btn_mis_reset")
                yield Static("", id="mission_log")
        yield Footer()

    def _reload_profiles(self) -> None:
        try:
            _, summary = load_and_validate_robot_profile(self.robot_profile)
            _, m_issues = validate_mission_profile(self.mission_profile, require_approved_for_live=True)
            self._cached_cal_text = (
                f"Profile Rev     : {summary.revision} (CalDate: {summary.calibration_date})\n"
                f"Wheel PPR       : {summary.encoder_ppr}\n"
                f"Motor Invert    : {summary.motor_invert}\n"
                f"Wheel D / B_eff : {summary.wheel_diameter_m} m / {summary.effective_track_width_m} m\n"
                f"PID Kp / Ki / FF: {summary.pid_kp} / {summary.pid_ki} / {summary.pid_ff}\n"
                f"ProvisionalCnt  : {len(summary.provisional_fields)}\n"
                f"Mission Issues  : {m_issues}"
            )
        except Exception as exc:
            self._cached_cal_text = f"Profile load error: {exc}"
        try:
            self.query_one("#cal_view", Static).update(self._cached_cal_text)
        except Exception:
            pass

    def on_mount(self) -> None:
        self.ros_cli = KarV2RosClient()
        self._reload_profiles()
        self.set_interval(0.25, self._refresh_views)

    def on_unmount(self) -> None:
        if self.ros_cli is not None:
            self.ros_cli.close(release_manual_motion=True)
            self.ros_cli = None

    def _run_bg(self, widget_id: str, fn: Callable[[KarV2RosClient], str]) -> None:
        cli = self.ros_cli
        if cli is None:
            return

        def _worker() -> None:
            try:
                msg = fn(cli)
            except Exception as exc:
                msg = f"Error: {exc}"
            try:
                self.call_from_thread(self._set_log_text, widget_id, msg)
            except Exception:
                pass

        threading.Thread(target=_worker, daemon=True).start()

    def _set_log_text(self, widget_id: str, msg: str) -> None:
        self.query_one(widget_id, Static).update(msg)

    def action_reload_profiles(self) -> None:
        self._reload_profiles()

    def action_emergency_stop(self) -> None:
        self._run_bg("#status_log", lambda cli: f"STOP requested: {cli.stop_all(abort_mission=True)}")

    def _refresh_views(self) -> None:
        if self.ros_cli is None:
            return
        snap = self.ros_cli.snapshot()
        ms = snap["mcu_status"]
        ws = snap["wheel_state"]
        imu = snap["imu_raw"]
        sc = snap["scan"]
        sup = snap["sup_status"]
        mis = snap["mission_status"]

        self.query_one("#status_view", Static).update(
            f"MCU Online      : {ms is not None}\n"
            f"MCU State       : {ms.state if ms else 'N/A'}  Faults: {hex(ms.fault_flags) if ms else 'N/A'}\n"
            f"PPR Calibrated  : {ms.ppr_calibrated if ms else 'N/A'}  ConfigRev: {ms.config_rev if ms else 'N/A'}\n"
            f"Physical Inhibit: {ms.physical_inhibit if ms else 'UNKNOWN'}\n"
            f"Supervisor Armed: {sup.armed if sup else 'N/A'}  Gate: {sup.gate_reason if sup else 'N/A'}\n"
            f"TF Ready        : {sup.tf_ready if sup else 'N/A'}  Scan Fresh: {sup.scan_fresh if sup else 'N/A'}"
        )

        self.query_one("#sensor_view", Static).update(
            f"Encoder Counts  : {list(ws.encoder_count) if ws else 'N/A'}\n"
            f"Pulse Hz        : {[round(x, 1) for x in ws.pulse_hz] if ws else 'N/A'}\n"
            f"Measured RPM    : {[round(x, 2) for x in ws.measured_rpm] if ws else 'N/A'}\n"
            f"IMU Accel m/s^2 : {[round(x, 3) for x in imu.accel_m_s2] if imu else 'N/A'}\n"
            f"IMU Gyro rad/s  : {[round(x, 4) for x in imu.gyro_rad_s] if imu else 'N/A'}\n"
            f"LiDAR Beams     : {len(sc.ranges) if sc else 'N/A'}"
        )

        self.query_one("#mission_view", Static).update(
            f"Mission State   : {mis.state} (Step {mis.step_index}/{mis.total_steps})\n"
            f"Ready To Start  : {mis.ready_to_start} (Approved={mis.mission_profile_approved})\n"
            f"Pose Trusted    : {mis.pose_trusted} ({mis.pose_x_m:.2f}, {mis.pose_y_m:.2f}) Dwell={mis.dwell_remaining_s:.1f}s"
            if mis else "Mission node offline"
        )

    def on_button_pressed(self, event: Button.Pressed) -> None:
        if self.ros_cli is None:
            return
        bid = event.button.id
        if bid in {"btn_stop_top", "btn_motor_cancel"}:
            self.action_emergency_stop()
        elif bid == "btn_clear_latch":
            self._run_bg("#status_log", lambda cli: f"Clear latch: {cli.clear_stop_and_fault()}")
        elif bid == "btn_reload_cfg":
            self._reload_profiles()
        elif bid in {"btn_fl", "btn_fr", "btn_rl", "btn_rr"}:
            mask = {"btn_fl": 1, "btn_fr": 2, "btn_rl": 4, "btn_rr": 8}[bid]
            self._run_bg(
                "#motor_log",
                lambda cli, m=mask, name=bid: f"Test {name}: {cli.wheel_test(wheel_mask=m, mode=McuWheelTest.Request.TEST_MODE_DUTY, duty_pct=20, target_rpm=0.0, duration_ms=500)}",
            )
        elif bid == "btn_mis_start":
            self._run_bg(
                "#mission_log",
                lambda cli: f"Mission start: {cli.mission_command(command=MissionCommand.Request.CMD_START, confirm_approved=True)}",
            )
        elif bid == "btn_mis_abort":
            self._run_bg(
                "#mission_log",
                lambda cli: f"Mission abort: {cli.mission_command(command=MissionCommand.Request.CMD_ABORT, confirm_approved=True)}",
            )
        elif bid == "btn_mis_reset":
            self._run_bg(
                "#mission_log",
                lambda cli: f"Mission reset: {cli.mission_command(command=MissionCommand.Request.CMD_RESET, confirm_approved=True)}",
            )


def run_tui(*, robot_profile: Path, mission_profile: Path) -> int:
    app = KarV2TuiApp(robot_profile=robot_profile, mission_profile=mission_profile)

    def _on_term(signum, frame):
        if app.ros_cli is not None:
            app.ros_cli.close(release_manual_motion=True)
        sys.exit(0)

    signal.signal(signal.SIGHUP, _on_term)
    signal.signal(signal.SIGTERM, _on_term)
    app.run()
    return 0
