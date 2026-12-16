cmake_minimum_required(VERSION 3.16)
project(karv2_description)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config launch rviz urdf
  DESTINATION share/${PROJECT_NAME}
)

if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/../../../config/robot_profile.yaml")
  install(FILES "${CMAKE_CURRENT_SOURCE_DIR}/../../../config/robot_profile.yaml"
    DESTINATION share/${PROJECT_NAME}/config
  )
endif()

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_urdf_xacro test/test_urdf_xacro.py)
endif()

ament_package()
