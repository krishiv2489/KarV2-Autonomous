"""Local read-only KarV2 ROS 2 monitor. No motor services or command publishers."""
from functools import partial
import argparse
import base64
import json
import math
import secrets
import threading
from collections import deque
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1] / 'dist'
SITE = 'https://karv2-mission-control-2489.racingskylark64.chatgpt.site'
RANGES = ('sonar_a', 'sonar_b', 'tof')
TOPICS = {
    **{key: ('/karv2/range/' + key, 'Range') for key in RANGES},
    'raw_range': ('/karv2/mcu/range', 'RangeSample'),
    'demand': ('/karv2/mcu/wheel_command', 'WheelCommand'),
    'diagnostics': ('/diagnostics', 'DiagnosticArray'),
    'joints': ('/joint_states', 'JointState'),
    'inertial': ('/imu/data_raw', 'Imu'),
    'manual': ('/karv2/cmd_vel_manual', 'Twist'),
    'nav': ('/cmd_vel_nav', 'Twist'),
    'smoothed': ('/cmd_vel_smoothed', 'Twist'),
    'safe': ('/cmd_vel_safe', 'Twist'),
    'speed_limit': ('/speed_limit','SpeedLimit'),
    'tf': ('/tf','TFMessage'),
    'static_tf': ('/tf_static','TFMessage'),
    'localization': ('/amcl_pose', 'PoseWithCovarianceStamped'),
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


def inhibit(value):
    return {1: 'STOP', 2: 'RELEASED'}.get(value, 'UNKNOWN')


def fields(msg, names):
    # Cast ROS fixed-array elements to native Python types before JSON encoding.
    def native(value):
        if isinstance(value, (str, int, float, bool)):
            return value
        return [v.item() if hasattr(v, 'item') else v for v in value]
    return {name: native(getattr(msg, name)) for name in names.split() if hasattr(msg, name)}


def faults(msg):
    flags = int(msg.fault_flags)
    found = []
    for name in dir(type(msg)):
        if name.startswith('FAULT_'):
            mask = getattr(type(msg), name)
            if flags & mask:
                found.append(name[6:])
                flags &= ~mask
    if flags:
        found.append('UNKNOWN ' + hex(flags))
    return found or ['None']


def project(key, m):
    if key in RANGES:
        if (not all(math.isfinite(v) for v in (m.range, m.min_range, m.max_range, m.field_of_view))
                or not 0 < m.min_range <= m.range <= m.max_range or m.field_of_view <= 0
                or m.header.frame_id != key + '_link' or m.radiation_type != int(key == 'tof')):
            raise ValueError('Invalid range or frame')
        return dict(distance_m=m.range, frame=m.header.frame_id, fov_rad=m.field_of_view,
                    minimum_m=m.min_range, maximum_m=m.max_range)
    if key == 'raw_range':
        if m.sensor not in range(3) or not m.mcu_stamp_us:
            raise ValueError('Unknown sensor or time')
        limits = (30, 2000) if m.sensor == 2 else (20, 4000)
        valid = limits[0] <= m.distance_mm <= limits[1]
        return dict(sensor=RANGES[m.sensor], boot=str(m.boot_id), stamp_us=str(m.mcu_stamp_us),
                    distance_mm=m.distance_mm if valid else None, valid=valid)
    if key == 'demand':
        return dict(mode=enum(m, 'MODE_', m.mode), owner=enum(m, 'OWNER_', m.owner_id),
                    host_stamp_ns=str(m.host_stamp_ns), **fields(m, 'seq lease_ms duty_pct target_rpm'))
    if key == 'diagnostics':
        result = {}
        for i, status in enumerate(m.status[:16]):
            prefix = f'{i+1} {status.name[:80]}'
            result[prefix] = f'{int.from_bytes(status.level, "big") if isinstance(status.level,bytes) else status.level} · {status.message[:200]}'
            for pair in status.values[:64]:
                result[prefix+' / '+pair.key[:96]] = pair.value[:160]
        return result
    if key in ('manual','nav','smoothed','safe'):
        return dict(speed=m.linear.x, yaw_rate=m.angular.z)
    if key == 'joints':
        return dict(names=list(m.name[:24]), position_rad=list(m.position[:24]),
                    velocity_rad_s=list(m.velocity[:24]))
    if key == 'speed_limit':
        return dict(value=m.speed_limit, units='%' if m.percentage else 'm/s', frame=m.header.frame_id)
    if key in ('tf','static_tf'):
        # Latest batch only. Do not imply that a complete connected TF tree exists.
        result = {}
        for i, edge in enumerate(m.transforms[:64]):
            t, r = edge.transform.translation, edge.transform.rotation
            result[f'{i+1} {edge.header.frame_id} → {edge.child_frame_id} (m, xyzw)'] = [
                t.x, t.y, t.z, r.x, r.y, r.z, r.w]
        return result
    if key == 'localization':
        pos = m.pose.pose.position
        return dict(frame=m.header.frame_id, x=pos.x, y=pos.y,
                    variance_x=m.pose.covariance[0], variance_y=m.pose.covariance[7])
    if key == 'inertial':
        def vector(v):
            return [v.x, v.y, v.z]
        return dict(frame=m.header.frame_id, accel=vector(m.linear_acceleration),
                    gyro=vector(m.angular_velocity))

    if key == 'wheels':
        return {'state': enum(m, 'STATE_', m.state),
                'inhibit': inhibit(getattr(m, 'physical_inhibit', 0)),
                'boot': str(m.boot_id) if hasattr(m, 'boot_id') else None,
                **fields(m, 'sample_seq config_rev last_cmd_seq owner_id fault_flags cmd_age_ms requested_duty_pct rpm_valid encoder_valid'),
                'pulse_hz': [float(v) if m.encoder_valid[i] and math.isfinite(v) else None
                             for i, v in enumerate(getattr(m,'pulse_hz',[]))],
                'rows': [[float(m.measured_rpm[i]) if m.rpm_valid[i] else None,
                          float(m.target_rpm[i]), int(m.applied_duty_pct[i]),
                          str(m.encoder_count[i]) if m.encoder_valid[i] else None,
                          enum(m, 'DIR_', m.dir_estimate[i])] for i in range(4)]}
    if key == 'mcu':
        return dict(boot=str(m.boot_id), faults=hex(m.fault_flags), duty=m.max_duty_pct,
                    rpm=m.max_rpm, calibrated=m.ppr_calibrated, watchdog=m.watchdog_ms,
                    inhibit=inhibit(m.physical_inhibit), fault_names=faults(m),
                    test_result=enum(m,'TEST_RESULT_',m.wheel_test_last_result),
                    identity=hex(m.imu_identity), address=hex(m.imu_address),
                    **fields(m, 'state config_rev config_generation config_persisted motor_output_ready '
                             'encoders_ready imu_ready owner_id last_cmd_seq last_cmd_age_ms reversal_deadtime_ms '
                             'encoder_error_count imu_error_count wheel_test_active wheel_test_mask uptime_ms '
                             'imu_publish_errors wheel_publish_errors status_publish_errors imu_missed_slots imu_no_sample'))
    if key == 'supervisor':
        return dict(gate=enum(m, 'GATE_REASON_', m.gate_reason), armed=m.armed,
                    inhibit={1:'STOP', 2:'RELEASED'}.get(m.physical_inhibit, 'UNKNOWN'),
                    connected=m.mcu_connected, localized=m.localization_trusted,
                    tf=m.tf_ready, scan=m.scan_fresh, faults=hex(m.fault_flags),
                    **fields(m, 'mcu_ready calibration_valid odom_fresh imu_fresh mcu_state owner_id '
                             'cmd_vx_mps cmd_wz_rad_s actual_vx_mps actual_wz_rad_s roll_rad pitch_rad'))
    if key == 'mission':
        return dict(state=enum(m, 'STATE_', m.state), abort=enum(m, 'ABORT_', m.abort_reason),
                    approved=m.mission_profile_approved, step=m.step_index, total=m.total_steps,
                    **fields(m, 'ready_to_start armed pose_trusted pose_x_m pose_y_m pose_yaw_rad '
                             'pose_cov_xy dwell_remaining_s elapsed_s'))
    if key == 'imu':
        if not m.valid:
            raise ValueError('IMU invalid')
        temperature = m.temperature_c
        # Gazebo supplies kinematics only. Preserve an unavailable thermometer as JSON null.
        if (math.isnan(temperature) and getattr(m, 'imu_identity', None) == 0
                and getattr(m, 'publish_stamp_us', None) == 0):
            temperature = None
        return dict(accel=list(map(float, m.accel_m_s2)), gyro=list(map(float, m.gyro_rad_s)),
                    temperature=temperature, **fields(m, 'accel_raw gyro_raw temp_raw sample_seq imu_identity'),
                    sample_to_publish_ms=(m.publish_stamp_us-m.mcu_stamp_us)/1000
                    if getattr(m,'publish_stamp_us',0) and m.publish_stamp_us >= m.mcu_stamp_us else None)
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
        self.receipts = {}
        self.boot = None
        self.source_boot = {}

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
            if key == 'mcu' and value and self.boot != value['boot']:
                if self.boot is not None:
                    self.values.clear()
                    self.receipts.clear()
                # A sensor can arrive before the first status. Never attribute
                # an earlier controller's readings to the newly identified MCU.
                for sensor, boot in self.source_boot.items():
                    if boot != value['boot']:
                        self.values.pop(sensor, None)
                        self.receipts.pop(sensor, None)
                self.source_boot.clear()
                self.boot = value['boot']
            if key in ('wheels', 'imu', 'raw_range'):
                boot = str(getattr(msg, 'boot_id', None))
                if self.boot is None:
                    self.source_boot[key] = boot
                elif boot != self.boot:
                    value = None
            stamps = self.receipts.setdefault(key, deque(maxlen=200))
            if stamps and received-stamps[-1] > 2:
                stamps.clear()
            stamps.append(received)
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
                state = 'invalid' if data is None else 'cached' if key in ('map','static_tf') else (
                    'stale' if age > (2 if key in ('mission','mcu','stop') else 1) else 'recent')
                row = dict(topic=topic, state=state, age=round(age, 2), seq=seq)
                stamps = self.receipts[key]
                if len(stamps) >= 2 and stamps[-1] > stamps[0] and age <= 2:
                    row['receipt_hz'] = round((len(stamps)-1)/(stamps[-1]-stamps[0]), 2)
                if state == 'recent' or (state == 'cached' and (include_map or key=='static_tf')):
                    row['data'] = data
                result[key] = row
            return result


# Fixed boot identifiers from sim_mcu_node.py and the Gazebo adapter.
SIM_BOOTS = {0x51A00001, 0xB5000001}
MCU_STREAMS = ('mcu', 'wheels', 'imu', 'raw_range')


def inspect_graph(node):
    """Reject mixed graphs. ROS discovery is evidence of origin, not authentication."""
    if node.count_publishers('/clock') or node.get_parameter('use_sim_time').value:
        return 'blocked'
    if any(name.startswith(('karv2_sim', 'gazebo', 'rosbag2_player', 'ros_gz_bridge'))
           for name in node.get_node_names()):
        return 'blocked'
    status = None
    for key in MCU_STREAMS:
        endpoints = node.get_publishers_info_by_topic(TOPICS[key][0])
        if len(endpoints) > 1 or any(
            ep.node_name != 'karv2_mcu' or ep.node_namespace != '/' for ep in endpoints
        ):
            return 'blocked'
        if key == 'mcu' and endpoints:
            status = endpoints[0]
    return 'karv2_mcu' if status else 'waiting'


class RoverFeed:
    """Expose observations only during a fresh, unambiguous MCU session."""

    def __init__(self, clock=time.monotonic):
        self.clock = clock
        self.lock = threading.Lock()
        self.source = 'waiting'
        self.checked = float('-inf')
        self.controller = None
        self.retired = deque(maxlen=16)
        self.last_stamp = {}
        self.cache = Cache(clock)

    def refresh(self, node):
        try:
            source = inspect_graph(node)
        except Exception as exc:
            source = 'blocked'
            node.get_logger().warning(f'Cannot check ROS publishers: {exc}', throttle_duration_sec=10)
        with self.lock:
            now = self.clock()
            if self.source != source or now - self.checked > 1.5:
                self.cache = Cache(self.clock)
            self.source = source
            self.checked = now

    def receive(self, key, msg):
        with self.lock:
            if self.source != 'karv2_mcu' or self.clock() - self.checked > 1.5:
                return
            if key in MCU_STREAMS and (not msg.boot_id or msg.boot_id in SIM_BOOTS):
                self.source = 'blocked'
                self.cache = Cache(self.clock)
                return
            if key in MCU_STREAMS:
                if key == 'mcu' and msg.boot_id != self.controller:
                    if msg.boot_id in self.retired or not msg.mcu_stamp_us:
                        return
                    if self.controller is not None:
                        self.retired.append(self.controller)
                        self.cache = Cache(self.clock)
                    self.controller = msg.boot_id
                    self.last_stamp.clear()
                if msg.boot_id != self.controller:
                    return
                stream = (key, msg.sensor if key == 'raw_range' else None)
                if msg.mcu_stamp_us <= self.last_stamp.get(stream, 0):
                    return
                self.last_stamp[stream] = msg.mcu_stamp_us
            self.cache.receive(key, msg)

    def snapshot(self, include_map=False):
        with self.lock:
            source = self.source
            if self.clock() - self.checked > 1.5:
                source = 'waiting'
            rows = self.cache.snapshot(include_map)
            if source == 'karv2_mcu' and rows['mcu']['state'] != 'recent':
                source = 'waiting'
            if source != 'karv2_mcu':
                rows = {key: dict(topic=topic, state='waiting') for key, (topic, _) in TOPICS.items()}
            else:
                rows['map']['boot'] = rows['mcu']['data']['boot']
            rows['mcu']['source'] = source
            return rows


def handler(cache, token=None):
    class Monitor(BaseHTTPRequestHandler):
        def from_site(self):
            return (token and self.headers.get('Origin') == SITE and
                    self.path in ('/api/status','/api/map') and
                    self.headers.get('Host') == f'127.0.0.1:{self.server.server_port}')

        def cors(self):
            self.send_header('Access-Control-Allow-Origin', SITE)
            self.send_header('Vary', 'Origin')
            self.send_header('Access-Control-Allow-Private-Network', 'true')
            self.send_header('Access-Control-Allow-Methods', 'GET')
            self.send_header('Access-Control-Allow-Headers', 'Authorization')

        def do_OPTIONS(self):
            if not self.from_site() or self.headers.get('Access-Control-Request-Method') != 'GET':
                return self.send_error(403)
            self.send_response(204)
            self.cors()
            self.end_headers()

        def do_GET(self):
            port = self.server.server_port
            if self.headers.get('Host') not in (f'localhost:{port}', f'127.0.0.1:{port}'):
                return self.send_error(403)
            origin = self.headers.get('Origin')
            if origin and origin not in (f'http://localhost:{port}', f'http://127.0.0.1:{port}'):
                if not self.from_site() or not secrets.compare_digest(
                        self.headers.get('Authorization', '').encode(), ('Bearer '+token).encode()):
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
                allowed = {'index.html', 'monitor.html', 'monitor.js', 'monitor.css', 'geometry.js',
                           'instruments.js', 'KarV2-integration.zip'}
                if name not in allowed or not file.is_file() or file.is_symlink():
                    return self.send_error(404)
                body, mime = file.read_bytes(), types[file.suffix]
            self.send_response(200)
            if self.from_site():
                self.cors()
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


def subscribe(node, cache, camera=False):
    from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy, ReliabilityPolicy
    from nav_msgs.msg import Odometry, OccupancyGrid
    from sensor_msgs.msg import LaserScan, Image, Range, JointState, Imu
    from diagnostic_msgs.msg import DiagnosticArray
    from geometry_msgs.msg import Twist, PoseWithCovarianceStamped
    from std_msgs.msg import Bool
    from nav2_msgs.msg import SpeedLimit
    from tf2_msgs.msg import TFMessage
    from karv2_interfaces.msg import (WheelState, McuStatus, SupervisorStatus, MissionStatus,
                                      ImuRaw, WheelCommand, RangeSample)
    types = {cls.__name__: cls for cls in (
        Odometry, OccupancyGrid, LaserScan, Image, Range, JointState, Imu, DiagnosticArray,
        Twist, PoseWithCovarianceStamped, Bool, SpeedLimit, TFMessage, WheelState, McuStatus,
        SupervisorStatus, MissionStatus, ImuRaw, WheelCommand, RangeSample)}
    for key, (topic, name) in TOPICS.items():
        if key == 'camera' and not camera:
            continue
        qos = qos_profile_sensor_data
        if key in ('map','static_tf'):
            qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        node.create_subscription(types[name], topic, partial(cache.receive, key), qos)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--camera', action='store_true', help='Subscribe to /camera/image_raw')
    parser.add_argument('--port', type=int, default=8765)
    parser.add_argument('--pair', action='store_true', help='Permit token-authenticated reads from the KarV2 website')
    args = parser.parse_args()
    import rclpy
    token = secrets.token_urlsafe(32) if args.pair else None
    cache = RoverFeed()
    server = ThreadingHTTPServer(('127.0.0.1', args.port), handler(cache, token))
    rclpy.init(args=[])
    node = rclpy.create_node('karv2_mission_monitor', start_parameter_services=False)
    try:
        cache.refresh(node)
        node.create_timer(0.5, lambda: cache.refresh(node))
        subscribe(node, cache, args.camera)
        if token:
            print('Private pairing token for this process only:', token, flush=True)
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
