cmake_minimum_required(VERSION 3.16)
project(karv2_bringup)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/../../../config/mission_igvc_draft.yaml")
  install(FILES "${CMAKE_CURRENT_SOURCE_DIR}/../../../config/mission_igvc_draft.yaml"
    DESTINATION share/${PROJECT_NAME}/config
  )
endif()

if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/../../../maps/igvc_draft_sim.yaml")
  install(FILES
    "${CMAKE_CURRENT_SOURCE_DIR}/../../../maps/igvc_draft_sim.yaml"
    "${CMAKE_CURRENT_SOURCE_DIR}/../../../maps/igvc_draft_sim.pgm"
    DESTINATION share/${PROJECT_NAME}/maps
  )
endif()

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_bringup_configs test/test_bringup_configs.py)
endif()

ament_package()
