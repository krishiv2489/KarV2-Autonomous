"""CI only. Publish observation fixtures on localhost. Never publish commands."""
import json
import os
import time
from urllib.request import urlopen
from threading import Thread

from bridge.monitor import Cache, inspect_graph, handler, subscribe, ThreadingHTTPServer, TOPICS


def main():
    if os.environ.get('ROS_DOMAIN_ID') != '93' or os.environ.get('ROS_AUTOMATIC_DISCOVERY_RANGE') != 'LOCALHOST':
        raise RuntimeError('Requires the isolated CI domain')
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from karv2_interfaces.msg import WheelState, ImuRaw, McuStatus, RangeSample, SupervisorStatus
    from sensor_msgs.msg import Range
    rclpy.init()
    node = rclpy.create_node('monitor_contract',start_parameter_services=False)
    cache = Cache()
    subscribe(node,cache,True)
    frames = {
        'mcu':McuStatus(boot_id=99,imu_identity=112,imu_address=104),
        'wheels':WheelState(boot_id=99),
        'imu':ImuRaw(boot_id=99,valid=True,mcu_stamp_us=500,publish_stamp_us=1500),
        'supervisor':SupervisorStatus(),
        'raw_range':RangeSample(sensor=2,boot_id=99,mcu_stamp_us=800,distance_mm=500),
        'tof':Range(radiation_type=1,min_range=.03,max_range=2.,field_of_view=.4,range=.5)
    }
    frames['tof'].header.frame_id='tof_link'
    frames['wheels'].encoder_valid[1]=1
    frames['wheels'].encoder_count[1]=2**55
    pubs={k:node.create_publisher(type(v),TOPICS[k][0],qos_profile_sensor_data) for k,v in frames.items()}
    with ThreadingHTTPServer(('127.0.0.1',0),handler(cache)) as server:
        thread=Thread(target=server.serve_forever,daemon=True)
        thread.start()
        try:
            deadline=time.monotonic()+12
            while time.monotonic()<deadline:
                for k,v in frames.items():
                    pubs[k].publish(v)
                for _ in range(8):
                    rclpy.spin_once(node,timeout_sec=.02)
                with urlopen(f'http://127.0.0.1:{server.server_port}/api/status',timeout=2) as response:
                    rows=json.load(response)
                if all(rows[k]['state']=='recent' for k in frames):
                    break
            assert all(rows[k]['state']=='recent' for k in frames),rows
            assert rows['imu']['data']['sample_to_publish_ms']==1
            assert rows['wheels']['data']['rows'][1][3]==str(2**55)
            assert rows['tof']['data']['distance_m']==.5
            assert rows['supervisor']['data']['inhibit']=='UNKNOWN'
            assert rows['mcu']['data']['identity']=='0x70'
            assert rows['demand']['state']=='waiting'
            assert inspect_graph(node) == 'blocked', 'Test publisher must never qualify as hardware'
            print('PASS Jazzy typed ROS observations through HTTP', len(rows), 'subscriptions')
        finally:
            server.shutdown()
            thread.join()
            node.destroy_node()
            rclpy.shutdown()


if __name__=='__main__':
    main()
