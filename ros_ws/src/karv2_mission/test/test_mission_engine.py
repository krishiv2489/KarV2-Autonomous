"""Unit tests for KarV2 competition mission state machine and geofence/abort rules."""

from __future__ import annotations

from pathlib import Path

from karv2_base.config_loader import validate_mission_profile
from karv2_mission.mission_engine import (
    ABORT_NAV_FAILED,
    ABORT_OPERATOR,
    ABORT_POSE_UNTRUSTED,
    ABORT_PROFILE_DISABLED,
    ABORT_TIMEOUT,
    MissionEngine,
    MissionObservation,
    STATE_ABORT_FAULT,
    STATE_AVOID_BOX,
    STATE_DONE,
    STATE_DWELL_1,
    STATE_DWELL_2,
    STATE_NAV_STOP,
    STATE_PARK,
    STATE_READY,
    STATE_SELF_CHECK,
    STATE_STOP_ACTION,
    STATE_TERRAIN,
    STATE_TURN,
    STATE_WAIT_FOR_ARM,
)

REPO_ROOT = Path(__file__).resolve().parents[4]
DRAFT_YAML = REPO_ROOT / "config" / "mission_igvc_draft.yaml"


def _obs(
    t: float,
    *,
    approved: bool = True,
    sup_ready: bool = True,
    armed: bool = True,
    nav_ready: bool = True,
    pose_trusted: bool = True,
    x: float = 1.5,
    y: float = 1.5,
    yaw: float = 0.0,
    vx: float = 0.0,
    wz: float = 0.0,
) -> MissionObservation:
    return MissionObservation(
        now_s=t,
        profile_approved_ok=approved,
        supervisor_ready=sup_ready,
        supervisor_armed=armed,
        nav_server_ready=nav_ready,
        pose_trusted=pose_trusted,
        pose_x_m=x,
        pose_y_m=y,
        pose_yaw_rad=yaw,
        actual_vx_mps=vx,
        actual_wz_rad_s=wz,
    )


def test_draft_profile_blocked_in_live_mode() -> None:
    cfg, issues = validate_mission_profile(DRAFT_YAML, require_approved_for_live=True)
    assert len(issues) >= 3
    eng = MissionEngine(cfg, allow_sim_draft=False)
    eng.step(_obs(0.0, approved=False, armed=False))
    assert eng.state == STATE_SELF_CHECK
    ok, act = eng.request_start(_obs(1.0, approved=False, armed=False))
    assert not ok
    assert eng.abort_reason == ABORT_PROFILE_DISABLED
    assert act.request_arm is False


def test_full_nominal_course_sequence_with_stationary_dwells_and_park() -> None:
    cfg, _ = validate_mission_profile(DRAFT_YAML, require_approved_for_live=False)
    eng = MissionEngine(cfg, allow_sim_draft=True)

    # Self check -> WAIT_FOR_ARM
    eng.step(_obs(0.0, armed=False))
    assert eng.state == STATE_WAIT_FOR_ARM

    # Operator start -> arm -> NAV_STOP
    ok, act = eng.request_start(_obs(1.0, armed=False))
    assert ok and act.request_arm and eng.state == STATE_READY
    act2 = eng.on_arm_result(True, _obs(1.1, armed=True))
    assert eng.state == STATE_NAV_STOP and act2.send_goal is not None and act2.send_goal.cid == "NAV_STOP"

    # Arrive at NAV_STOP -> DWELL_1; moving velocity delays dwell start until stationary
    act3 = eng.on_nav_result(True, _obs(10.0, x=5.5, y=1.5, vx=0.10))
    assert eng.state == STATE_DWELL_1 and act3.send_goal is None
    eng.step(_obs(10.5, x=5.5, y=1.5, vx=0.05))  # still moving
    assert eng.dwell_started_s is None
    eng.step(_obs(11.0, x=5.5, y=1.5, vx=0.0))   # stationary_since = 11.0
    eng.step(_obs(11.6, x=5.5, y=1.5, vx=0.0))   # verified >= 0.5s -> dwell_started = 11.6
    assert eng.dwell_started_s == 11.6
    eng.step(_obs(13.0, x=5.5, y=1.5, vx=0.0))   # 1.4s < 2.0s dwell
    assert eng.state == STATE_DWELL_1
    act4 = eng.step(_obs(13.7, x=5.5, y=1.5, vx=0.0))  # dwell complete -> AVOID_BOX_NORTH
    assert eng.state == STATE_AVOID_BOX and act4.send_goal.cid == "AVOID_BOX_NORTH"

    # Step through remaining checkpoints in mandatory order
    act5 = eng.on_nav_result(True, _obs(20.0, x=7.7, y=2.6))
    assert eng.state == STATE_AVOID_BOX and act5.send_goal.cid == "EAST_OPEN_TURN_ENTRY"
    act6 = eng.on_nav_result(True, _obs(30.0, x=10.2, y=1.8))
    assert eng.state == STATE_TERRAIN and act6.send_goal.cid == "TERRAIN_RAMP_ENTRY"
    assert act6.speed_limit_mps == eng.terrain_crawl_speed_mps and act6.speed_limit_mps < 0.10
    act7 = eng.on_nav_result(True, _obs(40.0, x=9.0, y=4.1))
    assert eng.state == STATE_TERRAIN and act7.send_goal.cid == "TERRAIN_UNEVEN_EXIT"
    assert act7.speed_limit_mps == eng.terrain_crawl_speed_mps
    act8 = eng.on_nav_result(True, _obs(60.0, x=2.7, y=4.1))
    assert eng.state == STATE_TURN and act8.send_goal.cid == "WEST_OPEN_TURN_EXIT"
    assert act8.speed_limit_mps == 0.0
    act9 = eng.on_nav_result(True, _obs(75.0, x=2.2, y=6.8))
    assert eng.state == STATE_STOP_ACTION and act9.send_goal.cid == "STOP_ACTION"

    # STOP_ACTION -> DWELL_2
    eng.on_nav_result(True, _obs(90.0, x=7.0, y=6.8))
    assert eng.state == STATE_DWELL_2
    eng.step(_obs(90.1, x=7.0, y=6.8))
    eng.step(_obs(90.7, x=7.0, y=6.8))
    act10 = eng.step(_obs(92.8, x=7.0, y=6.8))
    assert eng.state == STATE_PARK and act10.send_goal.cid == "PARK_FINISH"

    # Park finish checks full footprint inside finish zone (center 10.3, 6.8; size 2.5 x 2.0)
    act_done = eng.on_nav_result(True, _obs(105.0, x=10.3, y=6.8))
    assert eng.state == STATE_DONE and act_done.request_stop_disarm is True
    assert eng.step_index == len(eng.checkpoints)


def test_mission_aborts_on_geofence_timeout_nav_fail_and_operator() -> None:
    cfg, _ = validate_mission_profile(DRAFT_YAML, require_approved_for_live=False)

    # Geofence breach aborts & cancels goal
    eng = MissionEngine(cfg, allow_sim_draft=True)
    eng.step(_obs(0.0, armed=False))
    eng.request_start(_obs(1.0, armed=False))
    eng.on_arm_result(True, _obs(1.1, armed=True))
    act = eng.step(_obs(5.0, x=0.1, y=1.5))  # inside 0.35m margin -> breach!
    assert eng.state == STATE_ABORT_FAULT and eng.abort_reason == ABORT_POSE_UNTRUSTED
    assert act.cancel_active_goal and act.request_stop_disarm

    # Checkpoint timeout aborts
    eng.request_reset()
    eng.step(_obs(0.0, armed=False))
    eng.request_start(_obs(1.0, armed=False))
    eng.on_arm_result(True, _obs(1.1, armed=True))
    act_to = eng.step(_obs(70.0, x=3.0, y=1.5))
    assert eng.state == STATE_ABORT_FAULT and eng.abort_reason == ABORT_TIMEOUT
    assert act_to.cancel_active_goal and act_to.request_stop_disarm

    # Nav fail aborts
    eng.request_reset()
    eng.step(_obs(0.0, armed=False))
    eng.request_start(_obs(1.0, armed=False))
    eng.on_arm_result(True, _obs(1.1, armed=True))
    act_nf = eng.on_nav_result(False, _obs(10.0, x=3.0, y=1.5))
    assert eng.state == STATE_ABORT_FAULT and eng.abort_reason == ABORT_NAV_FAILED
    assert act_nf.request_stop_disarm

    # Operator abort
    eng.request_reset()
    eng.step(_obs(0.0, armed=False))
    eng.request_start(_obs(1.0, armed=False))
    eng.on_arm_result(True, _obs(1.1, armed=True))
    act_op = eng.request_abort(ABORT_OPERATOR)
    assert eng.state == STATE_ABORT_FAULT and eng.abort_reason == ABORT_OPERATOR
    assert act_op.cancel_active_goal and act_op.request_stop_disarm and act_op.speed_limit_mps == 0.0

    # Pose untrusted timeout (> 0.6s) aborts
    eng.request_reset()
    eng.step(_obs(0.0, armed=False))
    eng.request_start(_obs(1.0, armed=False))
    eng.on_arm_result(True, _obs(1.1, armed=True))
    eng.step(_obs(2.0, pose_trusted=False))
    act_pu = eng.step(_obs(2.7, pose_trusted=False))
    assert eng.state == STATE_ABORT_FAULT and eng.abort_reason == ABORT_POSE_UNTRUSTED
    assert act_pu.cancel_active_goal and act_pu.request_stop_disarm


def test_stop_sign_opencv_detector_synthetic_frame() -> None:
    import math
    import cv2
    import numpy as np
    from karv2_mission.vision import detect_red_octagon_bgr

    blank = np.zeros((240, 320, 3), dtype=np.uint8)
    assert detect_red_octagon_bgr(blank) is False

    img = np.full((240, 320, 3), 240, dtype=np.uint8)
    cx, cy, r = 160, 120, 45
    pts = np.array(
        [[int(cx + r * math.cos(math.pi / 8 + i * math.pi / 4)), int(cy + r * math.sin(math.pi / 8 + i * math.pi / 4))] for i in range(8)],
        dtype=np.int32,
    )
    cv2.fillPoly(img, [pts], (0, 0, 220))
    assert detect_red_octagon_bgr(img) is True

    img_green = np.full((240, 320, 3), 240, dtype=np.uint8)
    cv2.rectangle(img_green, (120, 80), (200, 160), (0, 200, 0), -1)
    assert detect_red_octagon_bgr(img_green) is False


def test_image_stride_and_invalid_payloads() -> None:
    from karv2_mission.vision import decode_bgr

    padded = bytes([1, 2, 3, 99, 4, 5, 6, 88])
    assert decode_bgr(padded, 2, 1, 4, "rgb8").tolist() == [[[3, 2, 1]], [[6, 5, 4]]]
    assert decode_bgr(padded, 2, 1, 4, "bgr8").tolist() == [[[1, 2, 3]], [[4, 5, 6]]]
    assert decode_bgr(padded[:-1], 2, 1, 4, "rgb8") is None
    assert decode_bgr(padded, 2, 2, 4, "rgb8") is None
    assert decode_bgr(padded, 2, 1, 4, "mono8") is None


def test_live_profile_rejects_ambiguous_approval_and_unsafe_rules(tmp_path):
    import yaml

    cfg, _ = validate_mission_profile(DRAFT_YAML, require_approved_for_live=False)
    cfg["metadata"].update(approved=True, origin="surveyed_field")
    cfg["rules_confirmation"].update(
        start_trigger_mode="operator_local_arm", prior_mapping_permitted=True,
        stop_sign_trigger_mode="camera_vision", scoring_and_boundary_faults="test fixture",
        dwell_nav_stop_s=2, dwell_stop_action_s=2)
    path = tmp_path / "test_only.yaml"

    def issues():
        path.write_text(yaml.safe_dump(cfg))
        return validate_mission_profile(path)[1]

    assert not issues()
    for section, field, invalid in [
        (cfg["metadata"], "approved", "false"),
        (cfg["rules_confirmation"], "prior_mapping_permitted", False),
        (cfg["rules_confirmation"], "stop_sign_trigger_mode", "camera_vison"),
        (cfg["rules_confirmation"], "start_trigger_mode", "unknown"),
        (cfg["rules_confirmation"], "dwell_nav_stop_s", True),
        (cfg["rules_confirmation"], "dwell_stop_action_s", float("nan")),
        (cfg["checkpoints"][0], "timeout_s", "inf"),
        (cfg["checkpoints"][0], "x_m", float("inf")),
    ]:
        original = section[field]
        section[field] = invalid
        assert issues(), field
        section[field] = original
