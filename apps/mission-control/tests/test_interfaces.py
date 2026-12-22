"""Check adapter fields against this checkout's custom ROS message definitions."""
from pathlib import Path
import unittest

from bridge.monitor import TOPICS, project

MSG = Path(__file__).resolve().parents[3]/'ros_ws/src/karv2_interfaces/msg'


def prototype(name):
    fields = {}
    for line in (MSG/(name+'.msg')).read_text().splitlines():
        line = line.split('#')[0].strip()
        if not line:
            continue
        typename, declaration = line.split(None,1)
        if '=' in declaration:
            field, value = declaration.split('=')
            fields[field.strip()] = int(value)
        else:
            count = int(typename.split('[')[1][:-1]) if '[' in typename else 0
            fields[declaration] = [1]*count if count else 1
    return type(name, (), fields)()


@unittest.skipUnless(MSG.is_dir(), 'Requires the full KarV2 checkout')
class InterfaceTest(unittest.TestCase):
    def test_ros_fields(self):
        for key in ('supervisor','mission','wheels','imu','mcu'):
            with self.subTest(topic=key):
                msg = prototype(TOPICS[key][1])
                data = project(key,msg)
                self.assertTrue(data)
                if key == 'supervisor':
                    self.assertEqual(data['gate'],'DISARMED')
                    self.assertEqual(data['inhibit'],'STOP')
                if key == 'wheels':
                    self.assertEqual(data['state'],'ARMED_IDLE')
                    self.assertEqual(data['rows'][0][-1],'FORWARD')
