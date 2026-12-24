#!/usr/bin/env python3
"""End-to-end simulation integration test launching full karv2_bringup (mode:=sim).

Verifies:
  1. Launch starts clean & DISARMED (zero auto-motion).
  2. Full TF tree map -> odom -> base_footprint -> base_link -> laser/imu_link resolves.
  3. Nav2 lifecycle nodes activate and AMCL/EKF publish trusted poses.
  4. Operator CMD_START triggers NAV_STOP goal via Nav2 -> velocity_smoother -> collision_monitor -> /cmd_vel_safe -> base -> sim_mcu.
  5. Rover physically progresses eastward toward (5.5, 1.5); CMD_ABORT cancels goal & latches STOP.
"""

from __future__ import annotations

import os
import signal
import subprocess
import sys
import time
from pathlib import Path

import rclpy
from rclpy.node import Node
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener

from karv2_interfaces.msg import MissionStatus, SupervisorStatus, WheelState
from karv2_interfaces.srv import MissionCommand

REPO_ROOT = Path(__file__).resolve().parents[1]


def main() -> int:
    os.environ["ROS_DOMAIN_ID"] = "43"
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

    proc = subprocess.Popen(
        cmd,
        env=env,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
        preexec_fn=os.setsid,
    )

    rclpy.init()
    node = Node("karv2_e2e_sim_tester")
    tf_buffer = Buffer()
    _tf_listener = TransformListener(tf_buffer, node)

    latest_sup: list[SupervisorStatus] = []
    latest_mis: list[MissionStatus] = []
    node.create_subscription(SupervisorStatus, "/karv2/supervisor/status", latest_sup.append, 10)
    node.create_subscription(MissionStatus, "/karv2/mission/status", latest_mis.append, 10)
    mis_cli = node.create_client(MissionCommand, "/karv2/mission/command")

    try:
        # 1. Wait for Nav2 lifecycle + AMCL + EKF + Mission WAIT_FOR_ARM.
        # The Pi 5 can legitimately spend more than 35 s activating all
        # lifecycle servers when the 17-node graph is starting under load;
        # this extends observation time without relaxing any readiness gate.
        deadline = time.monotonic() + 60.0
        tf_ok = False
        ready_ok = False
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
            try:
                tf_buffer.lookup_transform("map", "laser", rclpy.time.Time())
                tf_buffer.lookup_transform("map", "imu_link", rclpy.time.Time())
                tf_ok = True
            except Exception:
                tf_ok = False
            if latest_mis and latest_mis[-1].ready_to_start:
                ready_ok = True
            if tf_ok and ready_ok and latest_sup:
                break

        assert tf_ok, "TF chain map -> odom -> base_footprint -> base_link -> laser/imu_link failed to resolve"
        assert latest_sup and latest_sup[-1].armed is False, "System must boot DISARMED"
        assert ready_ok, f"Mission never reached ready_to_start (last={latest_mis[-1] if latest_mis else None})"

        start_x = latest_mis[-1].pose_x_m

        # 2. Operator explicit START
        assert mis_cli.wait_for_service(timeout_sec=5.0)
        fut = mis_cli.call_async(
            MissionCommand.Request(command=MissionCommand.Request.CMD_START, confirm_approved=True)
        )
        t0 = time.monotonic()
        while not fut.done() and time.monotonic() - t0 < 5.0:
            rclpy.spin_once(node, timeout_sec=0.05)
        assert fut.done() and fut.result().accepted, f"Mission start rejected: {fut.result() if fut.done() else None}"

        # 3. Verify Nav2 drives robot eastward through collision_monitor -> base -> sim_mcu
        move_deadline = time.monotonic() + 18.0
        moved = False
        while time.monotonic() < move_deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
            if latest_mis and latest_mis[-1].pose_x_m > start_x + 0.35:
                moved = True
                break
        assert moved, (
            f"Rover did not advance under Nav2 + Collision Monitor "
            f"(start_x={start_x}, last_mis={latest_mis[-1] if latest_mis else None}, "
            f"last_sup={latest_sup[-1] if latest_sup else None})"
        )

        # 4. Operator ABORT cancels goal and latches STOP
        afut = mis_cli.call_async(
            MissionCommand.Request(command=MissionCommand.Request.CMD_ABORT, confirm_approved=True)
        )
        t0 = time.monotonic()
        while not afut.done() and time.monotonic() - t0 < 5.0:
            rclpy.spin_once(node, timeout_sec=0.05)
        assert afut.done() and afut.result().accepted

        stop_deadline = time.monotonic() + 3.0
        while time.monotonic() < stop_deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
            if latest_sup and (not latest_sup[-1].armed) and latest_sup[-1].mcu_state == WheelState.STATE_STOP_LATCHED:
                break
        assert latest_sup[-1].armed is False
        assert latest_sup[-1].mcu_state == WheelState.STATE_STOP_LATCHED
        print(
            f"PASS: E2E sim bringup verified! TF=OK, start_x={start_x:.2f} -> progressed_x={latest_mis[-1].pose_x_m:.2f}, abort STOP_LATCHED=OK"
        )
        return 0
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        try:
            os.killpg(os.getpgid(proc.pid), signal.SIGINT)
            out_txt, _ = proc.communicate(timeout=8)
        except Exception:
            try:
                os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
            except Exception:
                pass
            out_txt = proc.stdout.read() if proc.stdout else ""
        if out_txt:
            log_file = REPO_ROOT / "artifacts" / "e2e_sim_launch.log"
            log_file.parent.mkdir(parents=True, exist_ok=True)
            log_file.write_text(out_txt, encoding="utf-8")


if __name__ == "__main__":
    sys.exit(main())
