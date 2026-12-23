"""Attach Harmonic systems to the expanded robot description in memory."""
import xml.etree.ElementTree as ET

from karv2_base.wheels import WHEEL_JOINT_NAMES, WHEEL_ORDER


def command_topic(wheel):
    return "/karv2/gz/" + wheel.lower() + "/velocity"


def instrument(xml, sensors):
    robot = ET.fromstring(xml)
    joints = {j.get("name") for j in robot.findall("joint")}
    system = ET.SubElement(robot, "gazebo")
    state = ET.SubElement(system, "plugin", filename="gz-sim-joint-state-publisher-system",
                          name="gz::sim::systems::JointStatePublisher")
    ET.SubElement(state, "topic").text = "/karv2/gz/joints"
    for wheel, name in zip(WHEEL_ORDER, WHEEL_JOINT_NAMES):
        if name not in joints:
            raise ValueError("Missing wheel joint " + name)
        ET.SubElement(state, "joint_name").text = name
        controller = ET.SubElement(system, "plugin", filename="gz-sim-joint-controller-system",
                                   name="gz::sim::systems::JointController")
        ET.SubElement(controller, "joint_name").text = name
        ET.SubElement(controller, "topic").text = command_topic(wheel)

    for key, kind, rate in (("imu", "imu", 40), ("lidar", "gpu_lidar", sensors["lidar"]["scan_frequency_hz"])):
        frame = sensors[key]["frame_id"]
        if frame not in {link.get("name") for link in robot.findall("link")}:
            raise ValueError("Missing sensor link " + frame)
        mount = ET.SubElement(robot, "gazebo", reference=frame)
        sensor = ET.SubElement(mount, "sensor", name=key, type=kind)
        ET.SubElement(sensor, "always_on").text = "true"
        ET.SubElement(sensor, "update_rate").text = str(rate)
        ET.SubElement(sensor, "gz_frame_id").text = frame
        ET.SubElement(sensor, "topic").text = "/karv2/gz/" + key
        if key == "lidar":
            sensor.append(ET.fromstring("""
              <lidar>
                <scan><horizontal><samples>360</samples><resolution>1</resolution>
                  <min_angle>-3.14159265</min_angle><max_angle>3.12413936</max_angle>
                </horizontal></scan>
                <range><min>0.12</min><max>12</max><resolution>0.01</resolution></range>
              </lidar>"""))
    return ET.tostring(robot, encoding="unicode")
