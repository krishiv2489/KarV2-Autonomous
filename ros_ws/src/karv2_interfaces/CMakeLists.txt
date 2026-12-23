cmake_minimum_required(VERSION 3.16)
project(karv2_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/WheelCommand.msg"
  "msg/WheelState.msg"
  "msg/McuStatus.msg"
  "msg/ImuRaw.msg"
  "msg/RangeSample.msg"
  "msg/SupervisorStatus.msg"
  "msg/MissionStatus.msg"
  "srv/McuArm.srv"
  "srv/McuStop.srv"
  "srv/McuConfig.srv"
  "srv/McuWheelTest.srv"
  "srv/SupervisorArm.srv"
  "srv/MissionCommand.srv"
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
