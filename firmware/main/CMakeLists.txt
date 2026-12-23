idf_component_register(
    SRCS
        "main.c"
        "motor_hw.c"
        "sensors_hw.c"
        "ranges.c"
        "nvs_store.c"
        "esp32_serial_transport.c"
        "../core/src/config_store.c"
        "../core/src/control_core.c"
        "../core/src/pid_controller.c"
        "../core/src/rpm_estimator.c"
        "../core/src/imu.c"
    INCLUDE_DIRS
        "."
        "../core/include"
    REQUIRES
        driver
        esp_timer
        nvs_flash
        micro_ros_espidf_component
)

# Only an opt-in ToF build downloads this dependency. No Arduino runtime.
if(CONFIG_KARV2_TOF)
    include(FetchContent)
    FetchContent_Declare(pololu_vl53
        GIT_REPOSITORY https://github.com/pololu/vl53l0x-arduino.git
        GIT_TAG 9f3773cb48d4e4e844d689cfc529a06f96d1d264)
    FetchContent_MakeAvailable(pololu_vl53)
    target_include_directories(${COMPONENT_LIB} PRIVATE tof ${pololu_vl53_SOURCE_DIR})
    target_sources(${COMPONENT_LIB} PRIVATE tof/tof.cpp ${pololu_vl53_SOURCE_DIR}/VL53L0X.cpp)
endif()
