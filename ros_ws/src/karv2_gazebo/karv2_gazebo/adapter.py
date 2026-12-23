"""Gazebo sensor and actuator transport behind the existing software MCU services."""
import math

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.clock import Clock, ClockType
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, JointState, LaserScan
from std_msgs.msg import Float64

from karv2_base.sim_mcu_node import KarV2SimMcuNode
from karv2_base.wheels import WHEEL_ORDER
from karv2_interfaces.msg import ImuRaw, WheelCommand, WheelState
from .feedback import Drive, Encoders, expired
from .isolation import check_isolation
from .model import command_topic


def nanos(header):
    return header.stamp.sec * 10**9 + header.stamp.nanosec


class GazeboMCU(KarV2SimMcuNode):
    def __init__(self):
        super().__init__(external_physics=True)
        self.declare_parameter("laser_frame_id", "laser")
        self._laser_frame = self.get_parameter("laser_frame_id").value
        self._boot_id = 0xB5000001
        self._enc = Encoders()
        self._drive = Drive()
        self._last = dict(joints=None, imu=None, scan=None)
        self._stamps = dict(joints=-1, imu=-1, scan=-1)
        self._published = -1
        self._imu_seq = 0
        self._outputs = [self.create_publisher(Float64, command_topic(w), 1) for w in WHEEL_ORDER]
        for typ, name, cb in ((Imu, "imu", self._imu), (LaserScan, "lidar", self._scan),
                              (JointState, "joints", self._joints)):
            self.create_subscription(typ, "/karv2/gz/" + name, cb, qos_profile_sensor_data)
        # Continue expiring leases even if /clock freezes.
        self.create_timer(.01, self._tick, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def _inputs(self):
        return ((self._last["joints"], self._watchdog_ms),
                (self._last["imu"], 1000 * self._profile.imu_timeout_s),
                (self._last["scan"], 1000 * self._profile.scan_timeout_s))

    def _ready(self):
        now = self._now_us() // 1000
        return not expired(now, now, self._watchdog_ms, self._inputs())

    def _record(self, key, msg):
        stamp = nanos(msg.header)
        if stamp <= self._stamps[key]:
            return False
        self._stamps[key] = stamp
        self._last[key] = self._now_us() // 1000
        return True

    def _scan(self, msg):
        if msg.ranges and self._record("scan", msg):
            msg.header.frame_id = self._laser_frame
            self._scan_pub.publish(msg)

    def _imu(self, msg):
        a, g = msg.linear_acceleration, msg.angular_velocity
        accel, gyro = [a.x, a.y, a.z], [g.x, g.y, g.z]
        if not all(map(math.isfinite, accel + gyro)) or not self._record("imu", msg):
            return
        self._imu_seq += 1
        self._imu_pub.publish(ImuRaw(
            mcu_stamp_us=nanos(msg.header) // 1000, boot_id=self._boot_id,
            sample_seq=self._imu_seq, valid=True, accel_m_s2=accel, gyro_rad_s=gyro,
            temperature_c=math.nan))

    def _joints(self, msg):
        sample = self._enc.sample(msg.name, msg.position, nanos(msg.header), self._ppr)
        if sample and self._record("joints", msg):
            self._encoder_count, self._actual_rpm = sample

    def _tick(self):
        now = self._now_us() // 1000
        active = self._state in (WheelState.STATE_ARMED_IDLE, WheelState.STATE_ACTIVE_DUTY,
                                 WheelState.STATE_ACTIVE_RPM)
        failed = active and expired(now, self._last_cmd_ms, self._watchdog_ms, self._inputs())
        zeros = [0.0] * 4
        output = self._drive.step(now, self._target_rpm if active and not failed else zeros,
                                  self._encoder_count, self._deadtime_ms, self._stall_ms)
        if failed or output is None:
            self._state = WheelState.STATE_STOP_LATCHED
            self._session_id = 0
            self._owner = WheelCommand.OWNER_NONE
            self._target_rpm = zeros
            output = zeros
        for pub, rpm in zip(self._outputs, output):
            pub.publish(Float64(data=rpm * math.tau / 60))
        if self._enc.stamp > self._published and (self._published < 0 or
                                                  self._enc.stamp - self._published >= 40000000):
            self._published = self._enc.stamp
            self._sample_seq += 1
            ws = self._wheel_message(self._published // 1000, now)
            for i, value in enumerate(output):
                if not value:
                    ws.applied_duty_pct[i] = 0
                    if self._actual_rpm[i]:
                        ws.dir_estimate[i] = WheelState.DIR_UNKNOWN
                        ws.rpm_valid[i] = 0
                        ws.measured_rpm[i] = math.nan
            self._ws_pub.publish(ws)


def main():
    check_isolation()
    rclpy.init()
    node = GazeboMCU()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
