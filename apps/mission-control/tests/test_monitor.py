import http.client
import json
import math
import threading
import unittest
from types import SimpleNamespace as Msg
from bridge.monitor import Cache, handler, project, ThreadingHTTPServer


class MonitorTest(unittest.TestCase):
    def setUp(self):
        self.now = 2
        self.cache = Cache(lambda: self.now)

    def test_dropout_and_recovery(self):
        self.assertEqual(self.cache.snapshot()['stop']['state'], 'waiting')
        self.cache.receive('stop', Msg(data=False))
        self.assertFalse(self.cache.snapshot()['stop']['data']['confirmed'])
        self.now += 3
        self.assertEqual(self.cache.snapshot()['stop']['state'], 'stale')
        self.assertNotIn('data', self.cache.snapshot()['stop'])
        self.cache.receive('stop', Msg(data=True))
        self.assertTrue(self.cache.snapshot()['stop']['data']['confirmed'])

    def test_nonfinite_and_invalid_imu(self):
        msg = Msg(valid=True, gyro_rad_s=[0,0,0], accel_m_s2=[0,0,9.8], temperature_c=25)
        self.cache.receive('imu', msg)
        self.assertEqual(self.cache.snapshot()['imu']['state'], 'recent')
        msg.temperature_c = math.nan
        self.cache.receive('imu', msg)
        self.assertEqual(self.cache.snapshot()['imu']['state'], 'invalid')
        self.cache.receive('imu', Msg(valid=False))
        self.assertNotIn('data', self.cache.snapshot()['imu'])

    def test_gazebo_imu_without_thermometer(self):
        msg = Msg(valid=True, gyro_rad_s=[0,0,0], accel_m_s2=[0,0,9.8],
                  temperature_c=math.nan, imu_identity=0, publish_stamp_us=0)
        self.cache.receive('imu', msg)
        self.assertIsNone(self.cache.snapshot()['imu']['data']['temperature'])
        msg.imu_identity = 0x70
        self.cache.receive('imu', msg)
        self.assertEqual(self.cache.snapshot()['imu']['state'], 'invalid')
        msg.imu_identity = 0
        msg.accel_m_s2[0] = math.nan
        self.cache.receive('imu', msg)
        self.assertEqual(self.cache.snapshot()['imu']['state'], 'invalid')

    def test_camera(self):
        import base64
        image = Msg(width=2, height=2, step=8, encoding='bgr8',
                    data=bytes(range(16)))
        data = project('camera',image)
        self.assertEqual(base64.b64decode(data['pixels']), bytes(range(6))+bytes(range(8,14)))
        image = Msg(width=481,height=1,step=481,encoding='mono8',data=bytes(481))
        self.assertEqual(project('camera',image)['width'],241)
        image.encoding='unsupported'
        self.cache.receive('camera',image)
        self.assertEqual(self.cache.snapshot()['camera']['state'],'invalid')

    def test_scan(self):
        msg = Msg(header=Msg(frame_id='laser'), angle_min=0, angle_increment=math.pi/2,
                  range_min=.1, range_max=5, ranges=[1,2,math.nan,math.inf,0,7])
        self.assertEqual(project('scan', msg)['points'], [[1,0],[0,2]])

    def test_map_cache(self):
        m = Msg(header=Msg(frame_id='map'), info=Msg(width=2,height=2,resolution=.05),
                data=[0,100,-1,0])
        self.cache.receive('map', m)
        self.now += 90
        self.assertNotIn('data', self.cache.snapshot()['map'])
        self.assertEqual(self.cache.snapshot(True)['map']['data']['cells'], [[0,100],[-1,0]])
        m.data = []
        self.cache.receive('map', m)
        self.assertEqual(self.cache.snapshot()['map']['state'],'invalid')

    def test_wheel_validity(self):
        m = Msg(state=0, measured_rpm=[1]*4, rpm_valid=[0,1,1,1], target_rpm=[2]*4,
                applied_duty_pct=[11]*4, encoder_valid=[1,0,1,1], encoder_count=[2**60]*4,
                dir_estimate=[0]*4)
        rows = project('wheels',m)['rows']
        self.assertIsNone(rows[0][0])
        self.assertEqual(rows[0][3],str(2**60))
        self.assertIsNone(rows[1][3])
        self.assertIn('UNKNOWN',rows[1][-1])

    def test_supervisor(self):
        m = Msg(gate_reason=16,armed=False,physical_inhibit=0,mcu_connected=False,
                localization_trusted=False,tf_ready=False,scan_fresh=False,fault_flags=4)
        self.assertEqual(project('supervisor',m)['inhibit'],'UNKNOWN')
        self.assertEqual(project('supervisor',m)['faults'],'0x4')

    def test_http(self):
        server = ThreadingHTTPServer(('127.0.0.1',0),handler(self.cache))
        thread = threading.Thread(target=server.serve_forever,daemon=True)
        thread.start()
        try:
            conn = http.client.HTTPConnection('127.0.0.1',server.server_port,timeout=3)
            def request(path, status, method='GET', headers=None):
                conn.request(method,path,headers=headers or {})
                response=conn.getresponse()
                self.assertEqual(response.status,status)
                return response.read()
            self.assertIn(b'Sensor console',request('/',200))
            self.assertEqual(json.loads(request('/api/status',200))['mcu']['state'],'waiting')
            self.assertEqual(json.loads(request('/api/map',200))['state'],'waiting')
            request('/../bridge/monitor.py',404)
            request('/app.js',404)
            request('/api/arm',404)
            request('/api/status',501,'POST')
            request('/api/status',403,headers={'Host':'unrelated.invalid'})
            conn.close()
        finally:
            server.shutdown()
            thread.join()
            server.server_close()


if __name__ == '__main__':
    unittest.main()
