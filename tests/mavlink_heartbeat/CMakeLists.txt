cmake_minimum_required(VERSION 3.10)

# MavlinkDriver + imu_mavlink: heartbeat both ways, HIGHRES_IMU read through the imu interface and timed.
#   ./mavlink_heartbeat <serial-device> [baud] [seconds]

# Without a build type CMake passes no -O flag, so the code runs unoptimized.
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

project(mavlink_heartbeat LANGUAGES CXX)

find_package(Threads REQUIRED)

add_executable(mavlink_heartbeat
    main.cpp
    ../../src/drivers/mavlink/mavlinkDriver.cpp
    ../../src/modules/IMU/imu_mavlink.cpp
)

target_include_directories(mavlink_heartbeat PRIVATE ../../include ../../config)
# SYSTEM so the warning flags don't report the generated MAVLink headers (anonymous structs)
target_include_directories(mavlink_heartbeat SYSTEM PRIVATE ../../external/mavlink)

target_compile_features(mavlink_heartbeat PRIVATE cxx_std_17)
target_compile_options(mavlink_heartbeat PRIVATE -Wall -Wextra -Wpedantic)
target_link_libraries(mavlink_heartbeat PRIVATE Threads::Threads)
