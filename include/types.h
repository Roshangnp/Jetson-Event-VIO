#pragma once


#include <array>
#include <cstdint>
#include "config.h"

using timestamp_us = uint32_t;


using evt21_word = uint64_t;
using evt21_buffer = uint64_t*;

using histogram_array = std::array<int16_t, cameraConfig::PIXEL_NUM>;
using time_surface = timestamp_us[cameraConfig::PIXEL_NUM];


struct event {
    uint16_t x;
    uint16_t y;
    timestamp_us t;
    uint8_t polarity;
};

// IMU samples, body frame FRD (as PX4 reports them). t_us is when the sample was taken in the IMU's
// own clock (PX4: time since its boot), 64 bit because timestamp_us wraps after ~71 min.
// host_time_ns is CLOCK_MONOTONIC on this computer when the sample arrived, for aligning it with
// the camera until there is a proper time sync.
struct gyro_sample {
    float x;    // rad/s
    float y;
    float z;
    uint64_t t_us;
    uint64_t host_time_ns;
};

struct accel_sample {
    float x;    // m/s^2
    float y;
    float z;
    uint64_t t_us;
    uint64_t host_time_ns;
};

struct mag_sample {
    float x;    // gauss
    float y;
    float z;
    uint64_t t_us;
    uint64_t host_time_ns;
};

struct attitude_sample {
    float w;    // quaternion, body to NED
    float x;
    float y;
    float z;
    uint64_t t_us;
    uint64_t host_time_ns;
};
