"""Host-only safety tests for the minimal KarV2 manual web controller."""

from __future__ import annotations

from pathlib import Path
from types import SimpleNamespace
import json
import threading
import time
import urllib.request

import pytest
from karv2_interfaces.msg import WheelCommand
from karv2_interfaces.srv import McuWheelTest, SupervisorArm

from karv2_tools.manual_web import ManualDriveAuthority, ManualWebError, _ManualHTTPServer


class FakeClock:
    def __init__(self) -> None:
        self.now = 0.0

    def __call__(self) -> float:
        return self.now


class FakeRosClient:
    def __init__(self, *, physical_inhibit: int = 2, state: int = 0, fault_flags: int = 0) -> None:
        self.status = SimpleNamespace(
            physical_inhibit=physical_inhibit,
            state=state,
            fault_flags=fault_flags,
            motor_output_ready=True,
            boot_id=11,
            mcu_stamp_us=1000,
            last_cmd_age_ms=0,
            max_rpm=75.0,
            max_duty_pct=35,
            wheel_test_active=False,
            wheel_test_last_result=0,
        )
        self.sup = SimpleNamespace(armed=False, gate_reason=1)
        self.arm_calls: list[dict[str, object]] = []
        self.twists: list[tuple[float, float]] = []
        self.disarm_calls = 0
        self.stop_calls = 0
        self.clear_calls = 0
        self.bench_calls: list[dict[str, object]] = []

    def snapshot(self) -> dict[str, object]:
        return {
            "mcu_status": self.status,
            "mcu_age_s": 0.1,
            "sup_status": self.sup,
            "sup_age_s": 0.1,
        }

    def supervisor_arm(self, **kwargs: object) -> SimpleNamespace:
        self.arm_calls.append(kwargs)
        self.sup.armed = True
        self.sup.gate_reason = 0
        self.status.state = 1
        return SimpleNamespace(accepted=True, session_id=99, gate_reason=0)

    def supervisor_disarm(self) -> SimpleNamespace:
        self.disarm_calls += 1
        self.sup.armed = False
        self.status.state = 0
        return SimpleNamespace(accepted=True)

    def publish_manual_twist(self, *, linear_x_mps: float, angular_z_rad_s: float) -> None:
        self.twists.append((linear_x_mps, angular_z_rad_s))

    def stop_all(self, *, abort_mission: bool = False) -> dict[str, bool]:
        del abort_mission
        self.stop_calls += 1
        self.sup.armed = False
        self.status.state = 4
        self.status.wheel_test_active = False
        return {"mcu_stop": True, "supervisor_stop": True}

    renewals = 0

    def refresh_wheel_test(self):
        self.renewals += 1

    def wheel_test(self, **kwargs: object) -> SimpleNamespace:
        self.bench_calls.append(dict(kwargs))
        if bool(kwargs.get("cancel")):
            self.status.wheel_test_active = False
            self.status.state = 0
            self.status.wheel_test_last_result = 3
        else:
            self.status.wheel_test_active = True
            self.status.state = 6
            self.status.wheel_test_last_result = 1
        self.status.mcu_stamp_us += 1
        return SimpleNamespace(
            accepted=True,
            reject_reason=0,
            state=self.status.state,
            request_id=len(self.bench_calls),
        )

    def complete_wheel_test(self) -> None:
        self.status.wheel_test_active = False
        self.status.state = 0
        self.status.wheel_test_last_result = 2
        self.status.mcu_stamp_us += 1

    def clear_stop_and_fault(self) -> SimpleNamespace:
        self.clear_calls += 1
        self.status.state = 0
        self.status.fault_flags = 0
        return SimpleNamespace(accepted=True)


def _authority(fake: FakeRosClient, clock: FakeClock) -> ManualDriveAuthority:
    return ManualDriveAuthority(
        fake,
        max_duty_pct=35,
        max_linear_vel_mps=0.12,
        max_angular_vel_rad_s=0.70,
        clock=clock,
        start_watchdog=False,
    )


def test_unknown_gpio4_feedback_blocks_manual_arm_without_touching_ros_arm() -> None:
    clock = FakeClock()
    fake = FakeRosClient(physical_inhibit=0)
    authority = _authority(fake, clock)

    with pytest.raises(ManualWebError, match="GPIO4 feedback"):
        authority.arm("browser-a")

    assert fake.arm_calls == []
    status = authority.status("browser-a")
    assert status["physical_inhibit"]["name"] == "UNKNOWN"
    assert status["physical_inhibit"]["verified_released"] is False
    assert "UNKNOWN" in status["physical_inhibit"]["blocker"]


def test_manual_drive_uses_supervisor_session_and_zeros_on_release() -> None:
    clock = FakeClock()
    fake = FakeRosClient()
    authority = _authority(fake, clock)

    arm_result = authority.arm("browser-a")
    assert arm_result["accepted"] is True
    result = authority.drive("browser-a", "forward", 50)
    assert result["linear_x_mps"] == pytest.approx(0.06)
    assert result["angular_z_rad_s"] == pytest.approx(0.0)
    assert fake.twists[-1] == pytest.approx((0.06, 0.0))
    assert fake.arm_calls[0]["max_duty_pct"] == 35
    assert fake.arm_calls[0]["action"] == SupervisorArm.Request.ACTION_ARM_BENCH_DUTY
    assert fake.arm_calls[0]["owner_id"] == WheelCommand.OWNER_MANUAL_BENCH
    assert fake.arm_calls[0]["max_rpm"] == 0.0

    authority.release("browser-a")
    assert fake.twists[-1] == pytest.approx((0.0, 0.0))
    assert fake.disarm_calls == 0
    assert authority.status("browser-a")["manual"]["armed"] is True
    assert authority.status("browser-a")["manual"]["holding"] is False
    authority.drive("browser-a", "reverse", 25)
    assert fake.twists[-1] == pytest.approx((-0.03, 0.0))


def test_direction_mapping_and_stop_latch_are_bounded() -> None:
    clock = FakeClock()
    fake = FakeRosClient()
    authority = _authority(fake, clock)
    authority.arm("browser-a")

    authority.drive("browser-a", "left", 100)
    assert fake.twists[-1] == pytest.approx((0.0, 0.70))
    authority.stop("operator STOP")
    assert fake.stop_calls == 1
    assert authority.status("browser-a")["manual"]["armed"] is False


def test_command_timeout_latches_stop_and_requires_explicit_rearm() -> None:
    clock = FakeClock()
    fake = FakeRosClient()
    authority = _authority(fake, clock)
    authority.arm("browser-a")
    authority.drive("browser-a", "reverse", 25)

    clock.now = 0.46
    assert authority.watchdog_tick() is True
    assert fake.stop_calls == 1
    assert authority.status("browser-a")["manual"]["armed"] is False
    with pytest.raises(ManualWebError, match="enable manual"):
        authority.drive("browser-a", "forward", 25)


def test_heartbeat_timeout_stops_an_idle_armed_session() -> None:
    clock = FakeClock()
    fake = FakeRosClient()
    authority = _authority(fake, clock)
    authority.arm("browser-a")
    clock.now = 1.21
    assert authority.watchdog_tick() is True
    assert fake.stop_calls == 1


def test_bench_requires_lifted_chassis_and_cutoff_acknowledgements() -> None:
    clock = FakeClock()
    fake = FakeRosClient(physical_inhibit=0)
    authority = _authority(fake, clock)

    with pytest.raises(ManualWebError, match="both"):
        authority.bench_authorize("browser-a", True, False)
    assert authority.status("browser-a")["bench"]["authorized"] is False
    assert fake.bench_calls == []


@pytest.mark.parametrize("feedback", [0, 1])
def test_bench_rejects_missing_or_asserted_feedback(feedback):
    fake = FakeRosClient(physical_inhibit=feedback)
    authority = _authority(fake, FakeClock())
    with pytest.raises(ManualWebError, match="inhibit"):
        authority.bench_authorize("browser-a", True, True)
    assert not fake.bench_calls


def test_bench_duty_respects_lower_cap_and_only_owner_renews():
    fake = FakeRosClient()
    fake.status.max_duty_pct = 25
    authority = _authority(fake, FakeClock())
    authority.bench_authorize("browser-a", True, True)
    for bad in (26, -26, 100):
        with pytest.raises(ManualWebError, match="duty"):
            authority.bench_start("browser-a", "ALL", "DUTY", bad, 500)
    started = authority.bench_start("browser-a", "ALL", "DUTY", 25, 500)
    with pytest.raises(ManualWebError, match="another browser"):
        authority.heartbeat("browser-b")
    assert fake.renewals == 0
    authority.heartbeat("browser-a")
    assert fake.renewals == 1
    assert started["service_accepted"] is True
    assert started["completion_result"] == "WAITING_FOR_COMPLETION"
    assert fake.bench_calls[-1] == {
        "wheel_mask": 15,
        "mode": McuWheelTest.Request.TEST_MODE_DUTY,
        "duty_pct": 25,
        "external_heartbeat": True,
        "target_rpm": 0.0,
        "duration_ms": 500,
        "cancel": False,
    }
    assert authority.status("browser-a")["bench"]["active"] is True

    cancelled = authority.bench_cancel("browser-a")
    assert cancelled["completion_result"] == "CANCELLED"
    assert fake.bench_calls[-1]["cancel"] is True
    assert fake.stop_calls == 0
    assert authority.status("browser-a")["physical_inhibit"]["name"] == "RELEASED_RUN"


def test_bench_rpm_validation_and_completion_are_distinct_from_acceptance() -> None:
    clock = FakeClock()
    fake = FakeRosClient()
    authority = _authority(fake, clock)
    authority.bench_authorize("browser-a", True, True)

    with pytest.raises(ManualWebError, match="magnitude"):
        authority.bench_start("browser-a", "RR", "RPM", 0, 500)
    started = authority.bench_start("browser-a", "RR", "RPM", -12.5, 1000)
    assert started["service_accepted"] is True
    assert started["completion_result"] == "WAITING_FOR_COMPLETION"
    assert fake.bench_calls[-1]["mode"] == McuWheelTest.Request.TEST_MODE_RPM
    assert fake.bench_calls[-1]["target_rpm"] == pytest.approx(-12.5)
    assert fake.bench_calls[-1]["duty_pct"] == 0

    fake.complete_wheel_test()
    for _ in range(40):
        if authority.status("browser-a")["bench"]["completion_result"] == "COMPLETED":
            break
        time.sleep(0.025)
    assert authority.status("browser-a")["bench"]["completion_result"] == "COMPLETED"
    assert fake.stop_calls == 0


def test_bench_heartbeat_timeout_latches_stop() -> None:
    clock = FakeClock()
    fake = FakeRosClient()
    authority = _authority(fake, clock)
    authority.bench_authorize("browser-a", True, True)
    authority.bench_start("browser-a", "FL", "DUTY", 20, 5000)

    clock.now = 1.21
    assert authority.watchdog_tick() is True
    assert fake.stop_calls == 1
    assert authority.status("browser-a")["bench"]["active"] is False
    assert authority.status("browser-a")["bench"]["completion_result"] == "STOP_LATCHED"


def test_second_browser_cannot_take_live_manual_lease_but_can_issue_stop() -> None:
    clock = FakeClock()
    fake = FakeRosClient()
    authority = _authority(fake, clock)
    authority.arm("browser-a")
    with pytest.raises(ManualWebError, match="another browser"):
        authority.drive("browser-b", "forward", 10)
    authority.stop("browser-b STOP")
    assert fake.stop_calls == 1


def test_ui_contains_touch_keyboard_and_deadman_paths() -> None:
    html = Path(__file__).parents[1] / "karv2_tools" / "static" / "manual.html"
    text = html.read_text(encoding="utf-8")
    for required in (
        "data-direction=\"forward\"",
        "data-direction=\"reverse\"",
        "data-direction=\"left\"",
        "data-direction=\"right\"",
        "pointerdown",
        "keydown",
        "/api/drive",
        "/api/release",
        "/api/stop",
        "/api/bench/authorize",
        "/api/bench/start",
        "/api/bench/cancel",
        "BENCH DEMONSTRATION — NOT GROUND DRIVING",
        "finite motor-test service",
        "pagehide",
    ):
        assert required in text


def test_http_surface_serves_ui_status_and_motion_endpoints() -> None:
    clock = FakeClock()
    fake = FakeRosClient()
    authority = _authority(fake, clock)
    server = _ManualHTTPServer(("127.0.0.1", 0), authority)
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    base = f"http://127.0.0.1:{server.server_address[1]}"
    cookie = ""

    def request(method: str, path: str, payload: dict[str, object] | None = None) -> dict[str, object] | bytes:
        nonlocal cookie
        data = json.dumps(payload or {}).encode("utf-8") if method == "POST" else None
        req = urllib.request.Request(base + path, data=data, method=method)
        if data is not None:
            req.add_header("Content-Type", "application/json")
        if cookie:
            req.add_header("Cookie", cookie)
        with urllib.request.urlopen(req, timeout=2.0) as response:
            set_cookie = response.headers.get("Set-Cookie")
            if set_cookie:
                cookie = set_cookie.split(";", 1)[0]
            body = response.read()
            if path == "/":
                return body
            return json.loads(body.decode("utf-8"))

    try:
        html = request("GET", "/")
        assert isinstance(html, bytes) and b"KarV2 supervised manual drive" in html
        status = request("GET", "/api/status")
        assert status["ok"] is True
        armed = request("POST", "/api/arm")
        assert armed["ok"] is True
        driven = request("POST", "/api/drive", {"direction": "forward", "speed_pct": 40})
        assert driven["ok"] is True
        assert fake.twists[-1] == pytest.approx((0.048, 0.0))
        released = request("POST", "/api/release")
        assert released["ok"] is True
        stopped = request("POST", "/api/stop", {"latch": True})
        assert stopped["ok"] is True
        assert fake.stop_calls == 1
    finally:
        server.shutdown()
        server.server_close()
        thread.join(timeout=2.0)
        authority.close()
