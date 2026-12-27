from types import SimpleNamespace as Msg
import unittest

from bridge.monitor import RoverFeed, SIM_BOOTS, TOPICS


class Graph:
    names = ['karv2_mcu']
    clock = 0

    def __init__(self):
        self.publishers = [Msg(node_name='karv2_mcu', node_namespace='/')]

    def count_publishers(self, topic):
        return self.clock

    def get_parameter(self, name):
        return Msg(value=False)

    def get_node_names(self):
        return self.names

    def get_publishers_info_by_topic(self, topic):
        return self.publishers if topic == TOPICS['mcu'][0] else []


def status(boot=123, stamp=100):
    return Msg(boot_id=boot, mcu_stamp_us=stamp, fault_flags=0, max_duty_pct=35, max_rpm=12.,
               ppr_calibrated=False, watchdog_ms=300, physical_inhibit=0,
               wheel_test_last_result=0, imu_identity=112, imu_address=104)


class RoverFeedTest(unittest.TestCase):
    def setUp(self):
        self.t = 1
        self.graph = Graph()
        self.feed = RoverFeed(lambda: self.t)
        self.feed.refresh(self.graph)

    def hidden(self, source):
        rows = self.feed.snapshot(True)
        self.assertEqual(rows['mcu']['source'], source)
        self.assertFalse(any('data' in row for row in rows.values()))

    def test_status_required_and_timeout(self):
        self.feed.receive('stop', Msg(data=True))
        self.hidden('waiting')
        self.feed.receive('mcu', status())
        self.assertEqual(self.feed.snapshot()['mcu']['source'], 'karv2_mcu')
        self.t += 1.2
        self.feed.refresh(self.graph)
        self.t += 1
        self.hidden('waiting')

    def test_replayed_status_never_renews_readings(self):
        self.feed.receive('mcu', status())
        self.t += 1.2
        self.feed.refresh(self.graph)
        for stamp in (0, 99, 100):
            self.feed.receive('mcu', status(stamp=stamp))
        self.t += 1.0
        self.hidden('waiting')
        self.feed.receive('mcu', status(stamp=101))
        self.assertEqual(self.feed.snapshot()['mcu']['source'], 'karv2_mcu')

    def test_late_boot_packets_and_frozen_imu(self):
        self.feed.receive('mcu', status())
        imu = Msg(boot_id=123, valid=True, mcu_stamp_us=300, gyro_rad_s=[0,0,0],
                  accel_m_s2=[0,0,9.8], temperature_c=25)
        self.feed.receive('imu', imu)
        self.t += 1.1
        self.feed.receive('imu', imu)
        self.assertEqual(self.feed.snapshot()['imu']['state'], 'stale')
        self.feed.receive('mcu', status(boot=124, stamp=1))
        self.feed.receive('mcu', status(boot=123, stamp=102))
        self.feed.receive('imu', imu)
        rows = self.feed.snapshot()
        self.assertEqual(rows['mcu']['data']['boot'], '124')
        self.assertEqual(rows['imu']['state'], 'waiting')

    def test_graph_silence(self):
        self.feed.receive('mcu', status())
        self.t += 1.6
        self.hidden('waiting')
        self.feed.refresh(self.graph)
        self.hidden('waiting')

    def test_reserved_boot_and_reconnect(self):
        for boot in [0, *SIM_BOOTS]:
            self.feed.refresh(self.graph)
            self.feed.receive('mcu', status())
            self.feed.receive('stop', Msg(data=True))
            self.feed.receive('mcu', status(boot))
            self.hidden('blocked')
            self.feed.refresh(self.graph)
            self.feed.receive('mcu', status(42))
            self.assertEqual(self.feed.snapshot()['stop']['state'], 'waiting')

    def test_reject_mixed_graph(self):
        for name in ['rosbag2_player', 'gazebo_mcu', 'karv2_sim_mcu', 'ros_gz_bridge']:
            self.graph.names = ['karv2_mcu', name]
            self.feed.refresh(self.graph)
            self.hidden('blocked')
        self.graph.names = ['karv2_mcu']
        self.graph.clock = 1
        self.feed.refresh(self.graph)
        self.hidden('blocked')

    def test_publisher_identity(self):
        for names, expected in [([], 'waiting'), (['other'], 'blocked'),
                                (['karv2_mcu'] * 2, 'blocked')]:
            self.graph.publishers = [Msg(node_name=n, node_namespace='/') for n in names]
            self.feed.refresh(self.graph)
            self.feed.receive('mcu', status())
            self.hidden(expected)


class ReleaseTest(unittest.TestCase):
    def test_hardware_entry_points(self):
        from pathlib import Path
        from package_kit import ASSETS, FILES

        dist = Path(__file__).resolve().parents[1] / 'dist'
        self.assertEqual((dist / 'index.html').read_bytes(), (dist / 'monitor.html').read_bytes())
        self.assertEqual(set(ASSETS), {p.name for p in dist.iterdir() if p.suffix != '.zip'})
        self.assertFalse(any(name.startswith('tests/') for name in FILES))
        for name in ASSETS:
            self.assertNotRegex((dist / name).read_text(), r'Preview sample|fixture\(|Mission simulator|sample_laser')
