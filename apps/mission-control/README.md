# KarV2 Mission Control · Rover link

The console is a read-only view of an existing ROS 2 Jazzy hardware graph. It starts
disconnected. There is no sample mode, replay, drive control or autonomous mission
execution on this site. The rotatable chassis is a reference drawing. Its viewing
angle is independent of rover orientation.

## Connect to the Pi

For logic-only commissioning, leave the motor power physically disconnected. Use the
reviewed hardware workspace and its dedicated ROS domain. The monitor does not start
an agent, open serial ports, launch a robot or modify the controller.

From the rover repository on the Pi, with the hardware graph already running:

```bash
source /opt/ros/jazzy/setup.bash
source ros_ws/install/setup.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
cd apps/mission-control
python3 bridge/monitor.py --pair
```

If using the downloaded package, run the last command in the extracted
`apps/mission-control` directory after sourcing the built rover workspace.
Add `--camera` for an existing RGB8, BGR8 or mono8 publisher on `/camera/image_raw`.
A camera stream requires its own hardware driver.

On the laptop, replace USER and PI_HOST with your Pi login and address:

```bash
ssh -N -o ExitOnForwardFailure=yes -L 127.0.0.1:8765:127.0.0.1:8765 USER@PI_HOST
```

Open https://karv2-mission-control-2489.racingskylark64.chatgpt.site and paste the
one-process token into the connection form. Keep the token private. It stays in
tab memory. If local network requests are blocked, use http://127.0.0.1:8765/
through the tunnel. Local access does not require pairing. Do not expose the port
on a public interface.

## Source checks and limitations

The bridge requires a recent status from a graph with one /karv2_mcu status
publisher and a nonzero boot ID. It rejects the built-in simulator and Gazebo
boot IDs, multiple publishers on an MCU sensor topic, unexpected MCU publisher
names, simulation time, /clock publishers and recognized replay or simulator
nodes. A missing status or expired discovery check hides all readings. A
mismatched boot ID invalidates the affected MCU stream. Browser versions with
the new source check decline older bridges. Restart the updated bridge and
reload the console after an upgrade.

ROS node names and boot IDs do not authenticate a device. Inspect the hardware
graph and keep replay tools and unrelated publishers off the rover domain.
Other topics, including maps, camera frames and processed estimates, depend on
their respective ROS publishers. Maps and static transforms can be cached.
Times show local receipt age. A connected bridge alone cannot establish that
a sensor works or the rover is safe to move.

The release package contains the console, read-only bridge, guide and packaging
script. Development tests are excluded. To rebuild the download run
`python3 package_kit.py` from this directory.
