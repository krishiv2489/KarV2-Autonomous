from types import SimpleNamespace as Msg
from unittest import TestCase
from threading import Thread
from http.client import HTTPConnection
from bridge.monitor import Cache, handler, ThreadingHTTPServer, SITE, project


class Connection(TestCase):
    def test_pairing_is_scoped(self):
        with ThreadingHTTPServer(('127.0.0.1', 0), handler(Cache(), 'example')) as server:
            thread = Thread(target=server.serve_forever, daemon=True)
            thread.start()
            try:
                def request(status, method='GET', path='/api/status', origin=SITE, value='example'):
                    conn = HTTPConnection('127.0.0.1', server.server_port, timeout=2)
                    conn.request(method, path, headers={'Origin':origin,'Authorization':'Bearer '+value,
                                 'Access-Control-Request-Method':'GET'})
                    response = conn.getresponse()
                    self.assertEqual(response.status, status)
                    self.assertEqual(response.getheader('Access-Control-Allow-Origin'), SITE if status<300 else None)
                    response.read()
                    conn.close()
                request(204,'OPTIONS')
                request(200)
                request(200,path='/api/map')
                request(403,origin='https://unrelated.invalid')
                request(403,value='bad')
                request(403,path='/index.html')
                request(403,path='/api/status?token=example')
                request(501,'POST')
            finally:
                server.shutdown()
                thread.join()

    def test_ranges_and_rates(self):
        t = [0.]
        c = Cache(lambda: t[0])
        m = Msg(header=Msg(frame_id='tof_link'), radiation_type=1, field_of_view=.4,
                range=.4, min_range=.03, max_range=2.)
        for i in range(3):
            t[0] += .1
            c.receive('tof',m)
        self.assertEqual(c.snapshot()['tof']['receipt_hz'],10.)
        self.assertEqual(c.snapshot()['tof']['data']['distance_m'],.4)
        for val in (0,2.5,float('nan')):
            m.range = val
            c.receive('tof',m)
            self.assertEqual(c.snapshot()['tof']['state'],'invalid')
        m.range = .4
        c.receive('sonar_a',m)
        self.assertNotIn('data',c.snapshot()['sonar_a'])
        raw = Msg(sensor=2,distance_mm=0,mcu_stamp_us=1,boot_id=5)
        self.assertIsNone(project('raw_range',raw)['distance_mm'])
        t[0]+=5
        self.assertNotIn('receipt_hz',c.snapshot()['tof'])

    def test_transform_and_speed_limit(self):
        c = Cache()
        v = Msg(x=1.,y=2.,z=3.,w=1.)
        edge = Msg(header=Msg(frame_id='odom'),child_frame_id='base',
                   transform=Msg(translation=v,rotation=v))
        c.receive('static_tf',Msg(transforms=[edge]))
        row = c.snapshot()['static_tf']
        self.assertEqual(row['state'],'cached')
        self.assertEqual(list(row['data'].values())[0], [1.,2.,3.,1.,2.,3.,1.])
        self.assertEqual(project('speed_limit',Msg(header=edge.header,percentage=False,
                                                    speed_limit=.1))['units'],'m/s')

    def test_boot_and_fault(self):
        class Status:
            FAULT_STALL_RL=32
            boot_id=1
            fault_flags=32|4096
            max_duty_pct=35
            max_rpm=12.
            ppr_calibrated=False
            watchdog_ms=300
            physical_inhibit=0
            wheel_test_last_result=0
            imu_identity=112
            imu_address=104
        m = Status()
        c = Cache()
        c.receive('raw_range',Msg(sensor=0,distance_mm=500,mcu_stamp_us=1,boot_id=99))
        self.assertEqual(c.snapshot()['raw_range']['state'],'recent')
        c.receive('mcu',m)
        self.assertEqual(c.snapshot()['raw_range']['state'],'waiting')
        self.assertEqual(c.snapshot()['mcu']['data']['fault_names'],['STALL_RL','UNKNOWN 0x1000'])
        c.receive('stop',Msg(data=False))
        m.boot_id=2
        c.receive('mcu',m)
        self.assertEqual(c.snapshot()['stop']['state'],'waiting')
        c.receive('raw_range',Msg(sensor=0,distance_mm=500,mcu_stamp_us=1,boot_id=1))
        self.assertEqual(c.snapshot()['raw_range']['state'],'invalid')
