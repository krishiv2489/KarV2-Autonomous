"""ROS 2 client wrapper for KarV2 CLI and Textual TUI."""

from __future__ import annotations

import secrets
import threading
import time
from typing import Any

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
from std_srvs.srv import Trigger

from karv2_interfaces.msg import (
    ImuRaw,
    McuStatus,
    MissionStatus,
    SupervisorStatus,
    WheelState,
)
from karv2_interfaces.srv import (
    McuConfig,
    McuStop,
    McuWheelTest,
    MissionCommand,
    SupervisorArm,
)


class KarV2RosClient:
    """Thread-safe ROS 2 client facade sharing one node across CLI/TUI operations."""

    def __init__(self) -> None:
        self._owns_rclpy = not rclpy.ok()
        if self._owns_rclpy:
            rclpy.init()
        self.node = Node(f"karv2_tools_client_{int(time.time() * 1000) % 100000}")
        self._lock = threading.Lock()
        self._req_seq = 0
        self._test_lock = threading.Lock()
        self._test_token = 0
        self._test_pending = None
        self._test_external = False

        self.mcu_status: McuStatus | None = None
        self.mcu_status_ts: float = 0.0
        self.wheel_state: WheelState | None = None
        self.wheel_state_ts: float = 0.0
        self.imu_raw: ImuRaw | None = None
        self.imu_raw_ts: float = 0.0
        self.scan: LaserScan | None = None
        self.scan_ts: float = 0.0
        self.sup_status: SupervisorStatus | None = None
        self.sup_status_ts: float = 0.0
        self.mission_status: MissionStatus | None = None
        self.mission_status_ts: float = 0.0

        self.imu_samples: list[ImuRaw] = []
        self.wheel_samples: list[WheelState] = []
        self._stream_stats = {
            name: {
                "count": 0,
                "first_mono": None,
                "last_mono": None,
                "last_mcu_stamp_us": None,
                "nonmonotonic_mcu_timestamps": 0,
            }
            for name in ("status", "wheel", "imu", "scan")
        }

        self.node.create_subscription(McuStatus, "/karv2/mcu/status", self._on_mcu_status, 10)
        self.node.create_subscription(WheelState, "/karv2/mcu/wheel_state", self._on_wheel_state, qos_profile_sensor_data)
        self.node.create_subscription(ImuRaw, "/karv2/mcu/imu", self._on_imu, qos_profile_sensor_data)
        self.node.create_subscription(LaserScan, "/scan", self._on_scan, qos_profile_sensor_data)
        self.node.create_subscription(SupervisorStatus, "/karv2/supervisor/status", self._on_sup, 10)
        self.node.create_subscription(MissionStatus, "/karv2/mission/status", self._on_mission, 10)

        self._mcu_stop_cli = self.node.create_client(McuStop, "/karv2/mcu/stop")
        self._mcu_cfg_cli = self.node.create_client(McuConfig, "/karv2/mcu/config")
        self._mcu_test_cli = self.node.create_client(McuWheelTest, "/karv2/mcu/wheel_test")
        self._sup_arm_cli = self.node.create_client(SupervisorArm, "/karv2/supervisor/arm")
        self._sup_stop_cli = self.node.create_client(Trigger, "/karv2/supervisor/stop")
        self._mission_cli = self.node.create_client(MissionCommand, "/karv2/mission/command")
        # Manual driving stays behind karv2_base_node.  This publisher never
        # writes the MCU topic directly; the supervisor owns the session,
        # velocity limits, freshness gate, and WheelCommand publication.
        self._manual_cmd_pub = self.node.create_publisher(Twist, "/karv2/cmd_vel_manual", 10)

        self._exec = SingleThreadedExecutor()
        self._exec.add_node(self.node)
        self._running = True
        self._test_timer = self.node.create_timer(0.075, self._test_timer_tick)
        self._spin_thread = threading.Thread(target=self._spin_loop, daemon=True)
        self._spin_thread.start()

    def _spin_loop(self) -> None:
        while self._running and rclpy.ok():
            try:
                self._exec.spin_once(timeout_sec=0.05)
            except Exception:
                time.sleep(0.05)

    def _next_req(self) -> int:
        with self._lock:
            self._req_seq += 1
            return self._req_seq

    def _on_mcu_status(self, msg: McuStatus) -> None:
        with self._lock:
            self._record_stream_locked("status", int(msg.mcu_stamp_us))
            self.mcu_status = msg
            self.mcu_status_ts = time.monotonic()

    def _on_wheel_state(self, msg: WheelState) -> None:
        with self._lock:
            self._record_stream_locked("wheel", int(msg.mcu_stamp_us))
            self.wheel_state = msg
            self.wheel_state_ts = time.monotonic()
            if len(self.wheel_samples) > 400:
                self.wheel_samples.pop(0)
            self.wheel_samples.append(msg)

    def _on_imu(self, msg: ImuRaw) -> None:
        with self._lock:
            self._record_stream_locked("imu", int(msg.mcu_stamp_us))
            self.imu_raw = msg
            self.imu_raw_ts = time.monotonic()
            if len(self.imu_samples) > 500:
                self.imu_samples.pop(0)
            self.imu_samples.append(msg)

    def _on_scan(self, msg: LaserScan) -> None:
        with self._lock:
            self._record_stream_locked("scan", None)
            self.scan = msg
            self.scan_ts = time.monotonic()

    def _on_sup(self, msg: SupervisorStatus) -> None:
        with self._lock:
            self.sup_status = msg
            self.sup_status_ts = time.monotonic()

    def _on_mission(self, msg: MissionStatus) -> None:
        with self._lock:
            self.mission_status = msg
            self.mission_status_ts = time.monotonic()

    def _record_stream_locked(self, name: str, mcu_stamp_us: int | None) -> None:
        stats = self._stream_stats[name]
        now = time.monotonic()
        stats["count"] += 1
        if stats["first_mono"] is None:
            stats["first_mono"] = now
        stats["last_mono"] = now
        if mcu_stamp_us is not None:
            previous = stats["last_mcu_stamp_us"]
            if previous is not None and mcu_stamp_us <= previous:
                stats["nonmonotonic_mcu_timestamps"] += 1
            stats["last_mcu_stamp_us"] = mcu_stamp_us

    def stream_stats(self) -> dict[str, dict[str, float | int | None]]:
        """Return bounded arrival-rate and timestamp-freshness diagnostics."""
        now = time.monotonic()
        with self._lock:
            result: dict[str, dict[str, float | int | None]] = {}
            for name, raw in self._stream_stats.items():
                count = int(raw["count"])
                first = raw["first_mono"]
                last = raw["last_mono"]
                span = (float(last) - float(first)) if first is not None and last is not None else 0.0
                result[name] = {
                    "count": count,
                    "observed_hz": ((count - 1) / span) if count >= 2 and span > 0.0 else 0.0,
                    "age_s": (now - float(last)) if last is not None else None,
                    "last_mcu_stamp_us": raw["last_mcu_stamp_us"],
                    "nonmonotonic_mcu_timestamps": int(raw["nonmonotonic_mcu_timestamps"]),
                }
            return result

    def snapshot(self) -> dict[str, Any]:
        now = time.monotonic()
        with self._lock:
            return {
                "mcu_status": self.mcu_status,
                "mcu_age_s": (now - self.mcu_status_ts) if self.mcu_status else None,
                "wheel_state": self.wheel_state,
                "wheel_age_s": (now - self.wheel_state_ts) if self.wheel_state else None,
                "imu_raw": self.imu_raw,
                "imu_age_s": (now - self.imu_raw_ts) if self.imu_raw else None,
                "scan": self.scan,
                "scan_age_s": (now - self.scan_ts) if self.scan else None,
                "sup_status": self.sup_status,
                "sup_age_s": (now - self.sup_status_ts) if self.sup_status else None,
                "mission_status": self.mission_status,
                "mission_age_s": (now - self.mission_status_ts) if self.mission_status else None,
            }

    def _call(self, cli, req, timeout_s: float = 2.5):
        # A topic can be discovered before a newly-created CLI process has
        # discovered the matching service endpoint.  Give discovery its own
        # bounded window instead of treating the first second as proof that
        # the service is absent.
        discovery_timeout_s = min(5.0, max(1.0, timeout_s))
        if not cli.wait_for_service(timeout_sec=discovery_timeout_s):
            return None
        fut = cli.call_async(req)
        deadline = time.monotonic() + timeout_s
        while not fut.done() and time.monotonic() < deadline:
            time.sleep(0.02)
        return fut.result() if fut.done() else None

    def stop_all(self, *, abort_mission: bool = False) -> dict[str, Any]:
        res_out: dict[str, Any] = {}
        # Do not use a one-shot service_is_ready() check here. Fast DDS
        # discovery can complete just after the CLI process starts, and a
        # skipped STOP request must never be reported as if it were sent.
        self._end_test_lease()
        treq = McuWheelTest.Request(request_id=self._next_req(), cancel=True)
        tres = self._call(self._mcu_test_cli, treq, timeout_s=1.0)
        res_out["wheel_test_cancel"] = bool(tres)

        sres = self._call(self._sup_stop_cli, Trigger.Request(), timeout_s=1.0)
        res_out["supervisor_stop"] = bool(sres and sres.success)

        mres = self._call(
            self._mcu_stop_cli,
            McuStop.Request(request_id=self._next_req(), latch_stop=True, clear_latch_and_fault=False),
            timeout_s=1.0,
        )
        res_out["mcu_stop"] = bool(mres and mres.accepted)

        if abort_mission:
            ares = self._call(
                self._mission_cli,
                MissionCommand.Request(command=MissionCommand.Request.CMD_ABORT, confirm_approved=True),
                timeout_s=1.0,
            )
            res_out["mission_abort"] = bool(ares and ares.accepted)
        return res_out

    def clear_stop_and_fault(self) -> Any:
        # Discovery can finish just after the CLI starts.  Do not make a
        # one-shot service_is_ready() decision and skip the authoritative
        # supervisor clear request; fall back to the MCU clear only when the
        # supervisor service cannot be reached within its bounded wait.
        supervisor_res = self._call(
            self._sup_arm_cli,
            SupervisorArm.Request(action=SupervisorArm.Request.ACTION_CLEAR_LATCH_AND_FAULT),
            timeout_s=2.5,
        )
        if supervisor_res is not None:
            return supervisor_res
        return self._call(
            self._mcu_stop_cli,
            McuStop.Request(request_id=self._next_req(), latch_stop=False, clear_latch_and_fault=True),
            timeout_s=2.5,
        )

    def read_mcu_config(self) -> McuConfig.Response | None:
        return self._call(
            self._mcu_cfg_cli,
            McuConfig.Request(operation=McuConfig.Request.OP_READ, request_id=self._next_req()),
        )

    def write_mcu_config(self, req: McuConfig.Request) -> McuConfig.Response | None:
        req.request_id = self._next_req()
        return self._call(self._mcu_cfg_cli, req, timeout_s=4.0)

    def _end_test_lease(self) -> None:
        with self._test_lock:
            self._test_token = 0
            self._test_request = 0

    def _test_timer_tick(self) -> None:
        self.refresh_wheel_test(external=False)

    def refresh_wheel_test(self, *, external: bool = True) -> None:
        """Only one outstanding renewal. Browser tests require an owner heartbeat."""
        with self._test_lock:
            if not self._test_token or external != self._test_external:
                return
            if time.monotonic() >= self._test_deadline:
                self._test_token = 0
                return
            try:
                if self._test_pending is not None:
                    if not self._test_pending.done():
                        return
                    if not self._test_pending.result().accepted:
                        self._test_token = 0
                        return
                self._test_seq += 1
                req = McuWheelTest.Request(
                    request_id=self._next_req(), session_id=self._test_token,
                    keepalive_seq=self._test_seq,
                )
                self._test_pending = self._mcu_test_cli.call_async(req)
            except Exception as exc:
                self._test_token = 0
                self.node.get_logger().error(f"Wheel test renewal stopped: {exc}")

    def wheel_test(
        self,
        *,
        wheel_mask: int,
        mode: int,
        duty_pct: int,
        target_rpm: float,
        duration_ms: int,
        cancel: bool = False,
        external_heartbeat: bool = False,
    ) -> McuWheelTest.Response | None:
        token = 0 if cancel else secrets.randbelow(0xffffffff) + 1
        with self._test_lock:
            self._test_token = 0
            self._test_request = token
        req = McuWheelTest.Request(
            request_id=self._next_req(),
            session_id=token,
            wheel_mask=wheel_mask,
            mode=mode,
            duty_pct=duty_pct,
            target_rpm=target_rpm,
            duration_ms=duration_ms,
            cancel=cancel,
        )
        response = self._call(self._mcu_test_cli, req, timeout_s=2.0)
        if token and response and response.accepted and response.request_id == req.request_id:
            with self._test_lock:
                if token == self._test_request:
                    self._test_token = token
                    self._test_seq = 0
                    self._test_external = external_heartbeat
                    self._test_deadline = time.monotonic() + duration_ms / 1000
                    self._test_pending = None
        return response

    def supervisor_arm(self, *, action: int, owner_id: int, max_duty_pct: int, max_rpm: float) -> SupervisorArm.Response | None:
        return self._call(
            self._sup_arm_cli,
            SupervisorArm.Request(
                action=action,
                owner_id=owner_id,
                max_duty_pct=max_duty_pct,
                max_rpm=max_rpm,
            ),
            timeout_s=3.0,
        )

    def supervisor_disarm(self) -> SupervisorArm.Response | None:
        """Release a manual session without clearing or bypassing MCU safety latches."""

        return self._call(
            self._sup_arm_cli,
            SupervisorArm.Request(
                action=SupervisorArm.Request.ACTION_DISARM,
                owner_id=0,
                max_duty_pct=0,
                max_rpm=0.0,
            ),
            timeout_s=1.5,
        )

    def publish_manual_twist(self, *, linear_x_mps: float, angular_z_rad_s: float) -> None:
        """Publish one bounded manual command to the existing base supervisor input."""

        msg = Twist()
        msg.linear.x = float(linear_x_mps)
        msg.angular.z = float(angular_z_rad_s)
        self._manual_cmd_pub.publish(msg)

    def supervisor_stop(self) -> Trigger.Response | None:
        """Request the authoritative supervisor STOP latch."""

        return self._call(self._sup_stop_cli, Trigger.Request(), timeout_s=1.0)

    def mission_command(self, *, command: int, confirm_approved: bool = False) -> MissionCommand.Response | None:
        return self._call(
            self._mission_cli,
            MissionCommand.Request(command=command, confirm_approved=confirm_approved),
            timeout_s=5.0,
        )

    def close(self, *, release_manual_motion: bool = True) -> None:
        self._end_test_lease()
        if release_manual_motion:
            try:
                snap = self.snapshot()
                st = snap.get("sup_status")
                ms = snap.get("mcu_status")
                # Never interrupt an active AUTONOMY mission on terminal disconnect;
                # ONLY stop manual/calibration/wheel_test sessions!
                if (ms and ms.wheel_test_active) or (st and st.armed and st.owner_id != 1):
                    self.stop_all(abort_mission=False)
            except Exception:
                pass
        self._running = False
        self._spin_thread.join(timeout=1.0)
        self._exec.shutdown()
        self.node.destroy_node()
        if self._owns_rclpy and rclpy.ok():
            rclpy.shutdown()
