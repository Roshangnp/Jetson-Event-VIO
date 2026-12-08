#pragma once

#include <cstdint>
#include "types.h"

// Public interface for an IMU, whether it streams over MAVLink from the flight controller
// (imu_mavlink) or is a sensor wired to the Jetson (later imu_SCH16T). The rest of the repo only
// uses this class. How a source is set up differs, so initialize() belongs to each implementation.
//
// Lifecycle: (implementation's initialize) -> start() -> getGyroSample() / getAccelSample() -> stop().
// Samples are buffered in rings; get*Sample() hand them out oldest first, each sample once.
// One consumer thread; the source may fill the rings from its own thread.
class imu {
public:
    imu() = default;
    virtual ~imu() = default;

    imu(const imu&) = delete;
    imu& operator=(const imu&) = delete;

    // starts the sample stream
    virtual void start() = 0;

    // stops the stream; buffered samples are discarded. Must not throw.
    virtual void stop() noexcept = 0;

    // copies the oldest unread sample into sample and returns true, or returns false if there is
    // no new sample
    virtual bool getGyroSample(gyro_sample& sample) = 0;
    virtual bool getAccelSample(accel_sample& sample) = 0;

    // samples overwritten before they were read (the consumer fell more than a ring behind),
    // since start()
    virtual std::uint64_t droppedSampleCount() const = 0;
};
