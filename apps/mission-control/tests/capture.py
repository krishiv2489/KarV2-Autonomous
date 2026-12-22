import json
from types import SimpleNamespace as NS
from bridge.record_odom import Capture

capture = Capture('/wheel/odom')
stamp = NS(sec=1, nanosec=0)
p = NS(x=0., y=0.)
msg = NS(header=NS(stamp=stamp, frame_id='odom'),
         pose=NS(pose=NS(position=p, orientation=NS(x=0,y=0,z=0,w=1))),
         twist=NS(twist=NS(linear=NS(x=.1), angular=NS(z=0))))
capture.append(msg)
stamp.sec += 1
p.x = .1
capture.append(msg)
try:
    capture.append(msg)
except ValueError:
    pass
else:
    raise AssertionError('duplicate timestamp accepted')
print(json.dumps(capture.data))
