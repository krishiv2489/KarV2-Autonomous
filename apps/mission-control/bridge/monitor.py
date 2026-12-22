"""Local read-only KarV2 ROS 2 monitor. No motor services or command publishers."""
from functools import partial
import argparse
import base64
import json
import math
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1] / 'dist'
TOPICS = {
    'wheels': ('/karv2/mcu/wheel_state', 'WheelState'),
    'mcu': ('/karv2/mcu/status', 'McuStatus'),
    'supervisor': ('/karv2/supervisor/status', 'SupervisorStatus'),
    'mission': ('/karv2/mission/status', 'MissionStatus'),
    'imu': ('/karv2/mcu/imu', 'ImuRaw'),
    'odom': ('/wheel/odom', 'Odometry'),
    'filtered': ('/odometry/filtered', 'Odometry'),
    'stop': ('/karv2/perception/stop_sign_confirmed', 'Bool'),
    'camera': ('/camera/image_raw', 'Image'),
    'scan': ('/scan', 'LaserScan'),
    'map': ('/map', 'OccupancyGrid'),
}


def enum(msg, prefix, value):
    return next((k[len(prefix):] for k in dir(type(msg))
                 if k.startswith(prefix) and getattr(type(msg), k) == value), f'UNKNOWN ({value})')


def project(key, m):
    if key == 'wheels':
        return {'state': enum(m, 'STATE_', m.state),
                'rows': [[m.measured_rpm[i] if m.rpm_valid[i] else None,
                          m.target_rpm[i], m.applied_duty_pct[i],
                          str(m.encoder_count[i]) if m.encoder_valid[i] else None,
                          enum(m, 'DIR_', m.dir_estimate[i])] for i in range(4)]}
    if key == 'mcu':
        return dict(boot=str(m.boot_id), faults=hex(m.fault_flags), duty=m.max_duty_pct,
                    rpm=m.max_rpm, calibrated=m.ppr_calibrated, watchdog=m.watchdog_ms)
    if key == 'supervisor':
        return dict(gate=enum(m, 'GATE_REASON_', m.gate_reason), armed=m.armed,
                    inhibit={1:'STOP', 2:'RELEASED'}.get(m.physical_inhibit, 'UNKNOWN'),
                    connected=m.mcu_connected, localized=m.localization_trusted,
                    tf=m.tf_ready, scan=m.scan_fresh, faults=hex(m.fault_flags))
    if key == 'mission':
        return dict(state=enum(m, 'STATE_', m.state), abort=enum(m, 'ABORT_', m.abort_reason),
                    approved=m.mission_profile_approved, step=m.step_index, total=m.total_steps)
    if key == 'imu':
        if not m.valid:
            raise ValueError('IMU invalid')
        return dict(accel=list(m.accel_m_s2), gyro=list(m.gyro_rad_s), temperature=m.temperature_c)
    if key in ('odom','filtered'):
        p, v = m.pose.pose.position, m.twist.twist
        return dict(frame=m.header.frame_id, x=p.x, y=p.y, speed=v.linear.x, yaw_rate=v.angular.z)
    if key == 'stop':
        return dict(confirmed=m.data)
    if key == 'camera':
        channels = {'rgb8':3, 'bgr8':3, 'mono8':1}.get(m.encoding)
        if not channels or not (0 < m.width <= 4096 and 0 < m.height <= 4096):
            raise ValueError('Unsupported camera format or size')
        if m.step < channels*m.width or m.height*m.step != len(m.data):
            raise ValueError('Bad camera stride')
        stride = max(1, math.ceil(max(m.width,m.height)/480))
        source = memoryview(m.data).cast('B')
        width, height = math.ceil(m.width/stride), math.ceil(m.height/stride)
        dest = bytearray(width*height*channels)
        for y in range(height):
            row = y*stride*m.step
            offset = y*width*channels
            for c in range(channels):
                dest[offset+c:offset+width*channels:channels] = bytes(
                    source[row+c:row+m.width*channels:channels*stride])
        return dict(width=width, height=height, encoding=m.encoding,
                    pixels=base64.b64encode(dest).decode('ascii'))
    if key == 'scan':
        points = []
        for i, r in enumerate(m.ranges):
            if math.isfinite(r) and 0 < r and m.range_min <= r <= m.range_max:
                angle = m.angle_min + i*m.angle_increment
                points.append([round(math.cos(angle)*r, 4), round(math.sin(angle)*r, 4)])
        return dict(frame=m.header.frame_id, count=len(points),
                    points=points[::max(1, math.ceil(len(points)/1440))])
    if key == 'map':
        w, h = m.info.width, m.info.height
        if not (w and h and w*h == len(m.data) and m.info.resolution > 0):
            raise ValueError('Invalid map dimensions')
        stride = max(1, math.ceil(max(w,h)/384))
        return dict(frame=m.header.frame_id, resolution=m.info.resolution, width=w, height=h,
                    cells=[list(m.data[i*w:(i+1)*w:stride]) for i in range(0,h,stride)])
    raise KeyError(key)


class Cache:
    def __init__(self, clock=time.monotonic):
        self.clock = clock
        self.lock = threading.Lock()
        self.values = {}
        self.sequence = 0
        self.next_frame = 0

    def receive(self, key, msg):
        received = self.clock()
        if key == 'camera':
            if received < self.next_frame:
                return
            self.next_frame = received + .25
        try:
            value = project(key, msg)
            json.dumps(value, allow_nan=False)
        except (TypeError, ValueError, AttributeError, IndexError, OverflowError):
            value = None
        with self.lock:
            self.sequence += 1
            self.values[key] = (received, value, self.sequence)

    def snapshot(self, include_map=False):
        with self.lock:
            now = self.clock()
            result = {}
            for key, (topic, _) in TOPICS.items():
                if key not in self.values:
                    result[key] = dict(topic=topic, state='waiting')
                    continue
                stamp, data, seq = self.values[key]
                age = now-stamp
                state = 'invalid' if data is None else 'cached' if key=='map' else (
                    'stale' if age > (2 if key in ('mission','mcu','stop') else 1) else 'recent')
                row = dict(topic=topic, state=state, age=round(age, 2), seq=seq)
                if state == 'recent' or (state == 'cached' and include_map):
                    row['data'] = data
                result[key] = row
            return result


def handler(cache):
    class Monitor(BaseHTTPRequestHandler):
        def do_GET(self):
            port = self.server.server_port
            if self.headers.get('Host') not in (f'localhost:{port}', f'127.0.0.1:{port}'):
                return self.send_error(403)
            path = self.path.split('?')[0]
            if path in ('/api/status','/api/map'):
                payload = cache.snapshot(path == '/api/map')
                if path == '/api/map':
                    payload = payload['map']
                body = json.dumps(payload, allow_nan=False).encode()
                mime = 'application/json'
            else:
                name = 'monitor.html' if path == '/' else path[1:]
                types = {'.js':'text/javascript', '.css':'text/css', '.html':'text/html',
                         '.png':'image/png', '.zip':'application/zip'}
                file = ROOT / name
                if '/' in name or file.suffix not in types or not file.is_file() or file.is_symlink():
                    return self.send_error(404)
                body, mime = file.read_bytes(), types[file.suffix]
            self.send_response(200)
            self.send_header('Content-Type', mime)
            self.send_header('Cache-Control', 'no-store')
            self.send_header('X-Content-Type-Options', 'nosniff')
            self.send_header('Cross-Origin-Resource-Policy', 'same-origin')
            self.send_header('X-Frame-Options', 'DENY')
            self.send_header('Content-Length', str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def log_message(self, *args):
            pass
    return Monitor


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--camera', action='store_true', help='Subscribe to /camera/image_raw')
    parser.add_argument('--port', type=int, default=8765)
    args = parser.parse_args()
    import rclpy
    from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy, ReliabilityPolicy
    from nav_msgs.msg import Odometry, OccupancyGrid
    from sensor_msgs.msg import LaserScan, Image
    from std_msgs.msg import Bool
    from karv2_interfaces.msg import WheelState, McuStatus, SupervisorStatus, MissionStatus, ImuRaw
    types = {cls.__name__:cls for cls in (Odometry, OccupancyGrid, LaserScan, Image, Bool,
             WheelState, McuStatus, SupervisorStatus, MissionStatus, ImuRaw)}
    cache = Cache()
    server = ThreadingHTTPServer(('127.0.0.1', args.port), handler(cache))
    rclpy.init(args=[])
    node = rclpy.create_node('karv2_mission_monitor', start_parameter_services=False)
    try:
        for key, (topic, name) in TOPICS.items():
            if key == 'camera' and not args.camera:
                continue
            qos = qos_profile_sensor_data
            if key == 'map':
                qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                 reliability=ReliabilityPolicy.RELIABLE)
            node.create_subscription(types[name], topic,
                                     partial(cache.receive, key), qos)
        thread = threading.Thread(target=server.serve_forever, daemon=True)
        thread.start()
        print(f'KarV2 monitor http://127.0.0.1:{server.server_port}', flush=True)
        try:
            rclpy.spin(node)
        except KeyboardInterrupt:
            pass
        finally:
            server.shutdown()
            thread.join()
    finally:
        server.server_close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
