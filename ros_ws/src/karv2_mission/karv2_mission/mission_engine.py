"""Pure deterministic state machine and geofence/zone verification for KarV2 competition mission."""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any


STATE_BOOT = 0
STATE_SELF_CHECK = 1
STATE_WAIT_FOR_ARM = 2
STATE_READY = 3
STATE_NAV_STOP = 4
STATE_DWELL_1 = 5
STATE_AVOID_BOX = 6
STATE_TERRAIN = 7
STATE_TURN = 8
STATE_STOP_ACTION = 9
STATE_DWELL_2 = 10
STATE_PARK = 11
STATE_DONE = 12
STATE_ABORT_FAULT = 13

ABORT_NONE = 0
ABORT_OPERATOR = 1
ABORT_SELF_CHECK_FAILED = 2
ABORT_PROFILE_DISABLED = 3
ABORT_POSE_UNTRUSTED = 4
ABORT_NAV_FAILED = 5
ABORT_SUPERVISOR_GATE = 6
ABORT_TIMEOUT = 7
ABORT_STOP_SIGN_MISSING = 8

STAGE_NAME_TO_STATE = {
    "NAV_STOP": STATE_NAV_STOP,
    "AVOID_BOX": STATE_AVOID_BOX,
    "TERRAIN": STATE_TERRAIN,
    "TURN": STATE_TURN,
    "STOP_ACTION": STATE_STOP_ACTION,
    "PARK": STATE_PARK,
}

STATE_NAMES = {
    STATE_BOOT: "BOOT",
    STATE_SELF_CHECK: "SELF_CHECK",
    STATE_WAIT_FOR_ARM: "WAIT_FOR_ARM",
    STATE_READY: "READY",
    STATE_NAV_STOP: "NAV_STOP",
    STATE_DWELL_1: "DWELL_1",
    STATE_AVOID_BOX: "AVOID_BOX",
    STATE_TERRAIN: "TERRAIN",
    STATE_TURN: "TURN",
    STATE_STOP_ACTION: "STOP_ACTION",
    STATE_DWELL_2: "DWELL_2",
    STATE_PARK: "PARK",
    STATE_DONE: "DONE",
    STATE_ABORT_FAULT: "ABORT_FAULT",
}


@dataclass(frozen=True)
class Checkpoint:
    cid: str
    stage: str
    x_m: float
    y_m: float
    yaw_rad: float
    xy_tolerance_m: float
    yaw_tolerance_rad: float
    timeout_s: float
    dwell_after: bool


@dataclass(frozen=True)
class MissionObservation:
    now_s: float
    profile_approved_ok: bool
    supervisor_ready: bool
    supervisor_armed: bool
    nav_server_ready: bool
    pose_trusted: bool
    pose_x_m: float
    pose_y_m: float
    pose_yaw_rad: float
    actual_vx_mps: float
    actual_wz_rad_s: float
    stop_sign_confirmed: bool = False
    stop_sign_required: bool = False


@dataclass(frozen=True)
class EngineAction:
    send_goal: Checkpoint | None = None
    cancel_active_goal: bool = False
    request_arm: bool = False
    request_stop_disarm: bool = False
    speed_limit_mps: float | None = None
    note: str = ""


class MissionEngine:
    """Deterministic competition mission state machine (zero ROS dependencies)."""

    def __init__(self, mission_cfg: dict[str, Any], *, allow_sim_draft: bool = False, robot_half_len_m: float = 0.19, robot_half_width_m: float = 0.175) -> None:
        self.allow_sim_draft = allow_sim_draft
        self.robot_half_len_m = robot_half_len_m
        self.robot_half_width_m = robot_half_width_m

        field = mission_cfg["field"]
        self.active_width_m = float(field["active_width_m"])
        self.active_height_m = float(field["active_height_m"])
        self.geofence_margin_m = float(field["geofence_margin_m"])

        rules = mission_cfg["rules_confirmation"]
        dwell1 = rules.get("dwell_nav_stop_s")
        dwell2 = rules.get("dwell_stop_action_s")
        self.dwell_nav_stop_s = float(dwell1) if dwell1 is not None else (2.0 if allow_sim_draft else 0.0)
        self.dwell_stop_action_s = float(dwell2) if dwell2 is not None else (2.0 if allow_sim_draft else 0.0)
        self.stop_sign_trigger_mode = str(rules.get("stop_sign_trigger_mode", "unconfirmed"))

        limits = mission_cfg["limits"]
        self.stationary_vel_thr = float(limits.get("stationary_vel_threshold_mps", 0.02))
        self.stationary_wz_thr = float(limits.get("stationary_wz_threshold_rad_s", 0.05))
        self.stationary_verify_s = float(limits.get("stationary_verify_s", 0.5))
        self.mission_total_timeout_s = float(limits.get("mission_total_timeout_s", 480.0))

        finish = mission_cfg["zones"]["finish"]
        self.finish_center_xy = (float(finish["center_xy_m"][0]), float(finish["center_xy_m"][1]))
        self.finish_size_xy = (float(finish["size_xy_m"][0]), float(finish["size_xy_m"][1]))

        zones = mission_cfg.get("zones", {})
        ramp_speed = float(zones.get("ramp", {}).get("max_crawl_speed_mps", 0.08))
        uneven_speed = float(zones.get("uneven", {}).get("max_crawl_speed_mps", 0.07))
        self.terrain_crawl_speed_mps = min(ramp_speed, uneven_speed)

        self.checkpoints: list[Checkpoint] = [
            Checkpoint(
                cid=str(cp["id"]),
                stage=str(cp["stage"]),
                x_m=float(cp["x_m"]),
                y_m=float(cp["y_m"]),
                yaw_rad=float(cp["yaw_rad"]),
                xy_tolerance_m=float(cp.get("xy_tolerance_m", 0.25)),
                yaw_tolerance_rad=float(cp.get("yaw_tolerance_rad", 0.25)),
                timeout_s=float(cp.get("timeout_s", 60.0)),
                dwell_after=bool(cp.get("dwell_after", False)),
            )
            for cp in mission_cfg["checkpoints"]
        ]

        self.state: int = STATE_SELF_CHECK
        self.abort_reason: int = ABORT_NONE
        self.step_index: int = 0
        self.mission_start_s: float | None = None
        self.step_start_s: float | None = None
        self.stationary_since_s: float | None = None
        self.dwell_started_s: float | None = None
        self.dwell_target_s: float = 0.0
        self.pose_untrusted_since_s: float | None = None
        self.goal_inflight: bool = False
        self._arm_grace_until_s: float = 0.0
        self._arm_confirmed_seen: bool = False

    def in_geofence(self, x_m: float, y_m: float) -> bool:
        m = self.geofence_margin_m
        return (m <= x_m <= self.active_width_m - m) and (m <= y_m <= self.active_height_m - m)

    def footprint_in_finish_zone(self, x_m: float, y_m: float, yaw_rad: float) -> bool:
        cx, cy = self.finish_center_xy
        fw, fh = self.finish_size_xy
        # Check all 4 footprint corners in map frame against finish rectangle
        hl, hw = self.robot_half_len_m, self.robot_half_width_m
        c, s = math.cos(yaw_rad), math.sin(yaw_rad)
        for lx, ly in ((hl, hw), (hl, -hw), (-hl, -hw), (-hl, hw)):
            wx = x_m + lx * c - ly * s
            wy = y_m + lx * s + ly * c
            if not ((cx - fw / 2.0) <= wx <= (cx + fw / 2.0) and (cy - fh / 2.0) <= wy <= (cy + fh / 2.0)):
                return False
        return True

    def ready_to_start(self, obs: MissionObservation) -> bool:
        return (
            self.state == STATE_WAIT_FOR_ARM
            and obs.profile_approved_ok
            and obs.supervisor_ready
            and obs.nav_server_ready
            and obs.pose_trusted
            and self.in_geofence(obs.pose_x_m, obs.pose_y_m)
        )

    def dwell_remaining_s(self, now_s: float) -> float:
        if self.state not in {STATE_DWELL_1, STATE_DWELL_2} or self.dwell_started_s is None:
            return 0.0
        return max(0.0, self.dwell_target_s - (now_s - self.dwell_started_s))

    def request_start(self, obs: MissionObservation) -> tuple[bool, EngineAction]:
        if not obs.profile_approved_ok:
            self.abort_reason = ABORT_PROFILE_DISABLED
            return False, EngineAction(note="profile_not_approved")
        if self.state != STATE_WAIT_FOR_ARM:
            return False, EngineAction(note=f"invalid_state_{self.state}")
        if not (obs.supervisor_ready and obs.nav_server_ready and obs.pose_trusted):
            self.abort_reason = ABORT_SELF_CHECK_FAILED
            return False, EngineAction(note="self_check_not_ready")
        if not self.in_geofence(obs.pose_x_m, obs.pose_y_m):
            self.abort_reason = ABORT_POSE_UNTRUSTED
            return False, EngineAction(note="start_pose_outside_geofence")

        self.abort_reason = ABORT_NONE
        self.step_index = 0
        self.mission_start_s = obs.now_s
        self.state = STATE_READY
        return True, EngineAction(request_arm=True, note="arm_and_start")

    def on_arm_result(self, accepted: bool, obs: MissionObservation) -> EngineAction:
        if self.state != STATE_READY:
            return EngineAction()
        if not accepted:
            return self._abort(ABORT_SUPERVISOR_GATE, "supervisor_arm_rejected")
        self._arm_grace_until_s = obs.now_s + 0.6
        self._arm_confirmed_seen = bool(obs.supervisor_armed)
        return self._dispatch_current_checkpoint(obs.now_s)

    def _dispatch_current_checkpoint(self, now_s: float) -> EngineAction:
        cp = self.checkpoints[self.step_index]
        self.state = STAGE_NAME_TO_STATE.get(cp.stage, STATE_NAV_STOP)
        self.step_start_s = now_s
        self.goal_inflight = True
        speed_limit = self.terrain_crawl_speed_mps if cp.stage == "TERRAIN" else 0.0
        return EngineAction(send_goal=cp, speed_limit_mps=speed_limit, note=f"dispatch:{cp.cid}")

    def on_nav_result(self, succeeded: bool, obs: MissionObservation) -> EngineAction:
        if not self.goal_inflight:
            return EngineAction()
        self.goal_inflight = False
        if self.state in {STATE_DONE, STATE_ABORT_FAULT, STATE_WAIT_FOR_ARM}:
            return EngineAction()
        if not succeeded:
            return self._abort(ABORT_NAV_FAILED, "nav2_goal_failed")

        cp = self.checkpoints[self.step_index]
        if cp.stage == "STOP_ACTION" and obs.stop_sign_required and not obs.stop_sign_confirmed:
            return self._abort(ABORT_STOP_SIGN_MISSING, "stop_sign_not_confirmed")

        if cp.dwell_after:
            self.state = STATE_DWELL_1 if cp.stage == "NAV_STOP" else STATE_DWELL_2
            self.dwell_target_s = self.dwell_nav_stop_s if self.state == STATE_DWELL_1 else self.dwell_stop_action_s
            self.stationary_since_s = None
            self.dwell_started_s = None
            return EngineAction(note=f"enter_dwell:{cp.cid}")

        if cp.stage == "PARK":
            if not self.footprint_in_finish_zone(obs.pose_x_m, obs.pose_y_m, obs.pose_yaw_rad):
                return self._abort(ABORT_NAV_FAILED, "footprint_not_fully_within_finish")
            # `step_index` is the number of completed checkpoints once the
            # mission reaches DONE; while a goal is active it is zero-based.
            self.step_index += 1
            self.state = STATE_DONE
            return EngineAction(request_stop_disarm=True, speed_limit_mps=0.0, note="park_finish_done")

        self.step_index += 1
        if self.step_index >= len(self.checkpoints):
            self.state = STATE_DONE
            return EngineAction(request_stop_disarm=True, speed_limit_mps=0.0, note="all_checkpoints_done")
        return self._dispatch_current_checkpoint(obs.now_s)

    def request_abort(self, reason: int = ABORT_OPERATOR) -> EngineAction:
        return self._abort(reason, "operator_or_fault_abort")

    def request_reset(self) -> None:
        self.state = STATE_SELF_CHECK
        self.abort_reason = ABORT_NONE
        self.step_index = 0
        self.mission_start_s = None
        self.step_start_s = None
        self.stationary_since_s = None
        self.dwell_started_s = None
        self.pose_untrusted_since_s = None
        self.goal_inflight = False
        self._arm_grace_until_s = 0.0
        self._arm_confirmed_seen = False

    def _abort(self, reason: int, note: str) -> EngineAction:
        self.state = STATE_ABORT_FAULT
        self.abort_reason = reason
        was_goal = self.goal_inflight
        self.goal_inflight = False
        return EngineAction(cancel_active_goal=was_goal, request_stop_disarm=True, speed_limit_mps=0.0, note=note)

    def step(self, obs: MissionObservation) -> EngineAction:
        if self.state == STATE_SELF_CHECK:
            if obs.profile_approved_ok and obs.supervisor_ready and obs.nav_server_ready and obs.pose_trusted:
                self.state = STATE_WAIT_FOR_ARM
            return EngineAction()

        if self.state in {STATE_WAIT_FOR_ARM, STATE_DONE, STATE_ABORT_FAULT}:
            return EngineAction()

        if self.state == STATE_READY:
            return EngineAction()

        # Active mission supervision
        if self.mission_start_s is not None and (obs.now_s - self.mission_start_s) > self.mission_total_timeout_s:
            return self._abort(ABORT_TIMEOUT, "mission_total_timeout")

        if obs.supervisor_armed:
            self._arm_confirmed_seen = True

        if not obs.supervisor_ready or (
            not obs.supervisor_armed and (self._arm_confirmed_seen or obs.now_s > self._arm_grace_until_s)
        ):
            return self._abort(ABORT_SUPERVISOR_GATE, "supervisor_disarmed_or_fault")

        if not obs.pose_trusted:
            if self.pose_untrusted_since_s is None:
                self.pose_untrusted_since_s = obs.now_s
            elif (obs.now_s - self.pose_untrusted_since_s) > 0.6:
                return self._abort(ABORT_POSE_UNTRUSTED, "pose_untrusted_timeout")
        else:
            self.pose_untrusted_since_s = None
            if not self.in_geofence(obs.pose_x_m, obs.pose_y_m):
                return self._abort(ABORT_POSE_UNTRUSTED, "geofence_breach")

        if self.goal_inflight and self.step_start_s is not None:
            cp = self.checkpoints[self.step_index]
            if (obs.now_s - self.step_start_s) > cp.timeout_s:
                return self._abort(ABORT_TIMEOUT, f"checkpoint_timeout:{cp.cid}")

        if self.state in {STATE_DWELL_1, STATE_DWELL_2}:
            stationary = (
                abs(obs.actual_vx_mps) <= self.stationary_vel_thr
                and abs(obs.actual_wz_rad_s) <= self.stationary_wz_thr
            )
            if not stationary:
                self.stationary_since_s = None
                self.dwell_started_s = None
                return EngineAction()
            if self.stationary_since_s is None:
                self.stationary_since_s = obs.now_s
                return EngineAction()
            if self.dwell_started_s is None:
                if (obs.now_s - self.stationary_since_s) >= self.stationary_verify_s:
                    self.dwell_started_s = obs.now_s
                return EngineAction()
            if (obs.now_s - self.dwell_started_s) >= self.dwell_target_s:
                self.step_index += 1
                if self.step_index >= len(self.checkpoints):
                    self.state = STATE_DONE
                    return EngineAction(request_stop_disarm=True, note="dwell_final_done")
                return self._dispatch_current_checkpoint(obs.now_s)

        return EngineAction()
