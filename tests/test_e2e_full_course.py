#!/usr/bin/env python3
"""Run the complete draft IGVC checkpoint sequence through the real ROS stack.

This is software-only evidence.  It launches the deterministic simulated MCU and
LiDAR, then drives the actual mission manager, Nav2, collision monitor, base
supervisor, and simulated MCU until PARK/DONE.  It never opens a hardware serial
port and does not authorize or imply physical rover motion.
"""

from __future__ import annotations

import os
import signal
import subprocess
import sys
import time
from pathlib import Path

import rclpy
from karv2_interfaces.msg import MissionStatus, SupervisorStatus, WheelState
from karv2_interfaces.srv import MissionCommand
from rclpy.node import Node
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener

REPO_ROOT = Path(__file__).resolve().parents[1]


def main() -> int:
    os.environ["ROS_DOMAIN_ID"] = os.environ.get("KARV2_E2E_DOMAIN", "44")
    os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"] = "LOCALHOST"
    env = os.environ.copy()
    cmd = [
        "ros2",
        "launch",
        "karv2_bringup",
        "karv2_bringup.launch.py",
        "mode:=sim",
        f"robot_profile:={REPO_ROOT / 'config' / 'robot_profile.yaml'}",
        f"mission_profile:={REPO_ROOT / 'config' / 'mission_igvc_draft.yaml'}",
        f"map_yaml:={REPO_ROOT / 'maps' / 'igvc_draft_sim.yaml'}",
        "allow_sim_draft:=true",
    ]
    log_path = REPO_ROOT / "artifacts" / "e2e_full_course_launch.log"
    log_path.parent.mkdir(parents=True, exist_ok=True)
    log_file = log_path.open("w", encoding="utf-8")
    proc = subprocess.Popen(
        cmd,
        env=env,
        stdout=log_file,
        stderr=subprocess.STDOUT,
        preexec_fn=os.setsid,
        text=True,
    )

    rclpy.init()
    node = Node("karv2_e2e_full_course_tester")
    tf_buffer = Buffer()
    TransformListener(tf_buffer, node)
    latest_mission: list[MissionStatus] = []
    latest_supervisor: list[SupervisorStatus] = []
    node.create_subscription(MissionStatus, "/karv2/mission/status", latest_mission.append, 20)
    node.create_subscription(SupervisorStatus, "/karv2/supervisor/status", latest_supervisor.append, 20)
    mission_cli = node.create_client(MissionCommand, "/karv2/mission/command")

    expected_states = {
        MissionStatus.STATE_NAV_STOP,
        MissionStatus.STATE_DWELL_1,
        MissionStatus.STATE_AVOID_BOX,
        MissionStatus.STATE_TERRAIN,
        MissionStatus.STATE_TURN,
        MissionStatus.STATE_STOP_ACTION,
        MissionStatus.STATE_DWELL_2,
        MissionStatus.STATE_PARK,
        MissionStatus.STATE_DONE,
    }
    seen_states: set[int] = set()

    def spin_until(predicate, timeout_s: float) -> bool:
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
            if latest_mission:
                seen_states.update(int(msg.state) for msg in latest_mission[-3:])
            if predicate():
                return True
        return False

    try:
        ready = spin_until(
            lambda: bool(latest_mission and latest_mission[-1].ready_to_start and latest_supervisor),
            45.0,
        )
        assert ready, f"sim mission never became ready (mission={latest_mission[-1:]}, supervisor={latest_supervisor[-1:]})"
        tf_buffer.lookup_transform("map", "base_footprint", rclpy.time.Time())
        assert latest_supervisor[-1].armed is False, "simulation must boot disarmed"

        assert mission_cli.wait_for_service(timeout_sec=5.0), "mission command service unavailable"
        start_future = mission_cli.call_async(
            MissionCommand.Request(command=MissionCommand.Request.CMD_START, confirm_approved=True)
        )
        assert spin_until(lambda: start_future.done(), 5.0), "mission start service timed out"
        assert start_future.result() is not None and start_future.result().accepted, (
            f"simulation mission start rejected: {start_future.result()}"
        )

        # The slow terrain checkpoint and Nav2 startup make 540 s a deliberate bound.
        completed = spin_until(
            lambda: bool(latest_mission and latest_mission[-1].state == MissionStatus.STATE_DONE),
            540.0,
        )
        assert completed, f"full course did not reach DONE (mission={latest_mission[-1:]}, seen={sorted(seen_states)})"
        final_mission = latest_mission[-1]
        assert expected_states.issubset(seen_states), (
            f"mission skipped checkpoint states: expected={sorted(expected_states)}, seen={sorted(seen_states)}"
        )
        assert final_mission.total_steps == 8 and final_mission.step_index == 8, (
            f"mission did not complete all 8 checkpoints: {final_mission}"
        )

        stopped = spin_until(
            lambda: bool(
                latest_supervisor
                and not latest_supervisor[-1].armed
                and latest_supervisor[-1].mcu_state == WheelState.STATE_STOP_LATCHED
            ),
            5.0,
        )
        assert stopped, f"mission completed without supervisor STOP latch: {latest_supervisor[-1:]}"
        print(
            "PASS: full draft course simulation completed "
            f"8/8 checkpoints, elapsed={final_mission.elapsed_s:.1f}s, "
            "PARK/DONE + STOP_LATCHED verified"
        )
        return 0
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        try:
            os.killpg(os.getpgid(proc.pid), signal.SIGINT)
            proc.wait(timeout=8)
        except Exception:
            try:
                os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
            except Exception:
                pass
        log_file.close()


if __name__ == "__main__":
    sys.exit(main())
