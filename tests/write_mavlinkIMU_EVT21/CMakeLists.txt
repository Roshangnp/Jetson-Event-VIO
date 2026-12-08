cmake_minimum_required(VERSION 3.10)

# Records the camera's raw EVT2.1 stream and PX4's HIGHRES_IMU at the same time:
#   ./write_mavlinkIMU_EVT21 <video-device> <sensor-device> <serial-device> <start-seconds> <record-seconds> [baud]

# Without a build type CMake passes no -O flag, so the code runs unoptimized.
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

project(write_mavlinkIMU_EVT21 LANGUAGES CXX)

find_package(Threads REQUIRED)

add_executable(write_mavlinkIMU_EVT21
    main.cpp
    ../../src/drivers/genx320/genx320Driver.cpp
    ../../src/drivers/mavlink/mavlinkDriver.cpp
    ../../src/modules/evt21Streamer/evt21Streamer.cpp
    ../../src/modules/addressEventCamera/evt21Decoder.cpp
    ../../src/modules/IMU/imu_mavlink.cpp
    ../../src/modules/fileWriter/writeEVT21.cpp
    ../../src/modules/fileWriter/writeIMU.cpp
)

target_include_directories(write_mavlinkIMU_EVT21 PRIVATE
    ../../include
    ../../config
    ../../src/modules/evt21Streamer
    ../../src/modules/addressEventCamera
    ../../src/modules/IMU
    ../../src/modules/fileWriter
)
# SYSTEM so the warning flags don't report the generated MAVLink headers (anonymous structs)
target_include_directories(write_mavlinkIMU_EVT21 SYSTEM PRIVATE ../../external/mavlink)

target_compile_features(write_mavlinkIMU_EVT21 PRIVATE cxx_std_17)
target_compile_options(write_mavlinkIMU_EVT21 PRIVATE -Wall -Wextra -Wpedantic)
target_link_libraries(write_mavlinkIMU_EVT21 PRIVATE Threads::Threads)
