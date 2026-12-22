# KarV2 Mission Control 0.5

Place this folder under apps/mission-control in the rover repo. From that directory run

    python3 -m http.server 8080 --bind 127.0.0.1 --directory dist

Open http://127.0.0.1:8080. Run the example in Missions, then choose Review in Replay. Select Inspection bay and switch to Telemetry or Digital twin. Review creates a timeline from the whole planned route, including future segments. Save missions locally or export JSON. Reload for the original sample replay.

## ROS 2 capture

On the Pi in a sourced ROS 2 workspace with odometry already running, check the publisher and capture 30 seconds to a new file.

    ros2 topic info /wheel/odom
    python3 bridge/record_odom.py run.json --seconds 30

Expected type is nav_msgs/msg/Odometry. Use --topic to select another odometry stream. The recorder subscribes only, requires valid increasing stamps and a stable frame, and stops at 30,000 samples. Copy run.json to the device running the browser. Open Missions → Library → Inspect ROS 2 odometry. Select the file and scrub the trace. The reader uses the recorded XY frame with positive Y up. Travel is the sum of successive planar displacements and can include drift. There is no upload or live control.

## Boundaries

The simulated map uses Y down. Do not send exported missions to Nav2. No measured map transform, localization, command bridge, camera inference, motor calibration or hardware validation is included. The simulated A* grid uses 10 cm cells and a 30 cm clearance model. Timings ignore acceleration and slip. The sample camera is illustrative.

## Regression checks

    node tests/navigation.cjs
    PYTHONPATH=. python3 -B tests/capture.py | node tests/odom.cjs

Rebuild the downloadable kit after editing with python3 package_kit.py. The tests exercise synthetic messages without ROS.
