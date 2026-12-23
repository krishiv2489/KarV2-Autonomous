# KarV2 Mission Control 0.8

Place this folder under apps/mission-control in the rover repo. From that directory run

    python3 package_kit.py
    python3 -m http.server 8080 --bind 127.0.0.1 --directory dist

Open http://127.0.0.1:8080. The site opens in simulated Replay. Run the example in Missions, then choose Review in Replay. Select Inspection bay and switch to Telemetry or Digital twin. Review creates a timeline from the whole planned route, including future segments. Save missions locally or export JSON. Reload for the original sample replay.

## ROS 2 capture

On the Pi in a sourced ROS 2 workspace with odometry already running, check the publisher and capture 30 seconds to a new file.

    ros2 topic info /wheel/odom
    python3 bridge/record_odom.py run.json --seconds 30

Expected type is nav_msgs/msg/Odometry. Use --topic to select another odometry stream. The recorder subscribes only, requires valid increasing stamps and a stable frame, and stops at 30,000 samples. Copy run.json to the device running the browser. Open Missions → Library → Inspect ROS 2 odometry. Select the file and scrub the trace. The reader uses the recorded XY frame with positive Y up. Travel is the sum of successive planar displacements and can include drift. This file viewer runs locally.

## Boundaries

The simulated map uses Y down. Do not send exported missions to Nav2. No measured map transform, localization, command bridge, camera inference, motor calibration or hardware validation is included. The simulated A* grid uses 10 cm cells and a 30 cm clearance model. Timings ignore acceleration and slip. The sample camera is illustrative.

## Regression checks

    node tests/navigation.cjs
    PYTHONPATH=. python3 -B tests/capture.py | node tests/odom.cjs

Rebuild the downloadable kit after editing with python3 package_kit.py. The tests exercise synthetic messages without ROS.

## Read-only ROS monitor

Use a sourced ROS 2 Jazzy environment with the existing KarV2 interfaces built. From the repository root, in a separate shell from existing publishers, run

    source /opt/ros/jazzy/setup.bash
    source ros_ws/install/setup.bash
    cd apps/mission-control
    python3 package_kit.py
    python3 bridge/monitor.py

Open http://127.0.0.1:8765 on the same machine. To view from the laptop while the server runs on the Pi, replace USER and PI_HOST in the following command and open the same URL on the laptop.

    ssh -N -L 8765:127.0.0.1:8765 USER@PI_HOST

The monitor binds to IPv4 loopback and has no login. Keep the endpoint local. No MCU command, arm service, waypoint, or TF publisher is created. Use an isolated simulation domain first. Check ROS_DOMAIN_ID, ros2 topic list -t and ros2 topic info -v /scan if data is missing. Match the running ROS graph. The console cannot distinguish physical and simulated publishers. Never mix both in the same domain.

The monitor exposes read-only GET /api/status and GET /api/map. The monitor polls about three times per second. Age means time since receipt by this process, independent of ROS source timestamps. Readings disappear after 1 second, or 2 seconds for mission, MCU status and sign confirmation. A quiet event publisher becomes stale, never a negative detection. Published maps use reliable transient-local QoS and stay marked cached with age. The grid is subsampled to 384 cells per side at most and uses a display-only occupancy threshold of 50. The scan view is sensor-local. No alignment or obstacle clearance is implied. Snapshot files include the displayed local data and may contain a floor plan.

Hosted pages support offline review and optional pairing. Opening Rover link creates a separate tab. If using the static development server, a missing bridge is expected. Run bash tests/check.sh from this directory to exercise the local tests. Discovery on the actual rover remains unverified.

### Camera

Pass --camera to bridge/monitor.py only when you want local camera images. Requires sensor_msgs/Image on /camera/image_raw with rgb8, bgr8 or mono8 encoding. Output is sampled at up to 4 frames per second and reduced to a maximum side of 480 pixels before polling. Images disappear when stale. The snapshot omits camera pixels. Stop confirmation uses a separate Bool topic and is not timestamp-aligned with the image. The bridge does not connect directly to an ESP32-CAM URL or run inference.

## Replay studio

Select a timeline diamond to inspect an event. The map follow control tracks the rover.
The map heading is counterclockwise from +X, with screen Y down. Equipment visibility
does not remove simulated objects from the scan. Camera imagery is illustrative.

- Ctrl or Command + K searches views, events and tools. B opens notes. Notes are local
  to this browser and simulated route. A report export includes notes in the interval.
- I sets start and O sets end at the current playhead. Clear the band with the X control.
  Arrow keys step one second when focus is outside the slider and model.
- Run analysis reports the full simulation or selected interval. It samples at up
  to 10 Hz with at most 12,001 points. Very short runs include both endpoints.
  The nearest distance is centre to model geometry, independent of heading.
  It can miss a minimum between samples. Turns count as zero linear speed.
  There is no swept footprint, safety guarantee or real-world calibration.
- Missions → Compare replans from home using the existing grid for each variant.
  Selecting an alternative resets simulated progress. Undo restores the draft settings.
- ROS monitor keeps 90 browser observations of stream receipt states and ages in memory.
  Export history excludes images and payloads. Switching sources clears the history.
  Polls are not ROS messages. This cannot establish the publisher rate or physical health.

Run bash tests/check.sh for offline checks. With Playwright and Chromium available,
run node tests/studio.cjs for four browser viewports. Set CHROMIUM_PATH if using
a separate Chromium executable. No ROS connection is needed.

## Rover link · firmware integration

Use the ROS 2 Jazzy workspace matching this checkout, including RangeSample. An older
workspace needs a rebuild before the bridge can import its generated interfaces.
The bridge consumes existing publishers. It does not start a serial agent, connect
to a device, flash firmware, launch range drivers or issue control requests.
Keep motor power disconnected during logic checks. No arming, driving or
configuration changes are part of this workflow.

On the Pi, from the repository root with the same ROS environment and domain as
the existing publishers, choose one bridge mode. For local use only, run

    source /opt/ros/jazzy/setup.bash
    source ros_ws/install/setup.bash
    cd apps/mission-control
    python3 bridge/monitor.py

Open http://127.0.0.1:8765/ on the Pi. For browser access from another computer,
forward the port in a separate terminal there, replacing USER and PI_HOST.

    ssh -N -o ExitOnForwardFailure=yes -L 127.0.0.1:8765:127.0.0.1:8765 USER@PI_HOST

The local URL now works on that computer too. Keep the bridge on loopback.
Other local processes can read it. Use only on trusted machines.

To pair the hosted Rover link instead, run this in place of the default bridge
in the same sourced shell and directory. Use the default port and the SSH tunnel.

    python3 bridge/monitor.py --pair

Open https://karv2-mission-control-2489.racingskylark64.chatgpt.site/monitor.html
and enter the printed token directly there. Never put it in chat, a URL, or a
log. Pairing permits that exact origin to read the two GET endpoints with the
token. Approve local network access if prompted and trusted. Browser policy
or hosting restrictions may block pairing. In that case open the local URL.
Disconnect clears the token in this tab. Stop the bridge to revoke the token.
Restarting generates a new token. Camera frames are opt-in via --camera.
Camera data is accessible to paired clients but excluded from snapshot files.

### Reading the instruments

- Overview shows reported gates, physical feedback, MCU faults, active bounds,
  wheel validity and measured values. The model can rotate for inspection.
  Its geometry is illustrative. A static wheel mesh implies no physical motion state.
- Motion traces compare supervisor requests and actual estimates, wheel RPM and
  duty. Browser points are polls, not every MCU sample. Gaps represent unavailable
  observations. Never use this stream for control or timing certification.
- Perception reads ROS scan, cached occupancy grid, optional camera and three
  sensor_msgs/Range topics. Disabled or absent publishers stay unavailable.
  Raw range is the most recent multiplexed observation. Three simultaneous
  converted channels require the optional karv2_ranges node and matching frames.
- Signals includes raw and processed IMU, joint states, diagnostic key-values,
  supervisor and mission evidence, odometry, velocity stages, speed limits, latest TF batches, AMCL, stop-sign
  confirmation and observed wheel requests. No session tokens are displayed.
  Receipt rates include invalid messages and reflect recent callbacks at the bridge.
- A bridge connection does not identify the physical rover. Check publisher
  provenance independently. Unknown inhibit feedback stays UNKNOWN. A zero
  fault word cannot establish safe motion. No emergency-stop control is provided.
- Mission editing, simulation, replay and engineering estimates never dispatch
  actions. A camera feed needs a ROS Image publisher. The bridge does not add
  sign inference, localization, SLAM or Nav2.

### Integration checks

In CI, tests/jazzy_graph.py uses localhost domain 93 with synthetic observation
publishers and no device. The optional node tests/paired.cjs test requires
Playwright with Chromium, python3, and an unused loopback port 8765. It serves
the local build at the expected origin in an isolated test browser, grants that
test context local network access and reads an HTTP server with synthetic data.
No deployed page or physical device is used in this test.
