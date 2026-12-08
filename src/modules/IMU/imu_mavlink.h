#pragma once

#include <cstddef>
#include <cstdint>
#include <mutex>

#include "imu.h"
#include "sampleRing.h"
#include "../../drivers/mavlink/mavlinkDriver.h"

// IMU samples from the flight controller over MAVLink: HIGHRES_IMU messages, which PX4 builds from
// its integrated IMU data (IMU_INTEG_RATE, ~320 Hz measured over TELEM2). The receive thread of the
// MavlinkDriver pushes each message into the gyro and accel rings; the consumer reads them through
// the imu interface.
//
// Order of calls, because handlers must be added before the driver starts and the rate can only be
// requested after:
//   driver.initialize() -> imu.initialize(driver) -> driver.start() -> imu.start() -> ...
//   -> imu.stop() -> driver.stop()
// Lifetime: the driver's receive thread calls into this object, so the driver must be stopped (or
// destroyed) before this object is destroyed: declare the imu_mavlink before the MavlinkDriver.
// For the same reason the destructor doesn't touch the driver, which may already be gone, and so
// doesn't restore PX4's rate: call stop() while the driver is running for that.
class imu_mavlink : public imu {
public:
    // ~1.6 s at 320 Hz
    static constexpr std::size_t RING_SIZE = 512;  // 16 KB per ring
    // requested HIGHRES_IMU interval: shorter than PX4's 2.5 ms sample period, so every MAVLink
    // loop sends whatever new sample it has (PX4 still sends each sample at most once)
    static constexpr std::int32_t HIGHRES_IMU_INTERVAL_US = 1000;

    imu_mavlink() = default;

    // registers the HIGHRES_IMU handler. driver must be initialized and not started.
    void initialize(MavlinkDriver& driver);

    // asks the autopilot for HIGHRES_IMU at HIGHRES_IMU_INTERVAL_US (blocks for the COMMAND_ACK) and
    // starts accepting samples. The driver must be started. Throws std::runtime_error if the
    // autopilot refuses or doesn't answer (the state is unchanged, so start() can be retried).
    void start() override;

    // stops accepting samples, clears the rings and asks the autopilot for its default rate again
    // (errors ignored).
    void stop() noexcept override;

    bool getGyroSample(gyro_sample& sample) override;
    bool getAccelSample(accel_sample& sample) override;
    std::uint64_t droppedSampleCount() const override;

private:
    // CLOSED -> INITIALIZED (initialize) -> STARTED (start); stop() -> INITIALIZED, so start()
    // can be called again while the driver runs.
    enum class State : std::uint8_t {
        CLOSED,
        INITIALIZED,
        STARTED
    };

    // runs on the driver's receive thread
    void handleHighresImu(const mavlink_message_t& message, std::uint64_t host_time_ns);

    MavlinkDriver* driver_ = nullptr;
    State state_ = State::CLOSED;

    // guards everything below; the handler takes it for one push per ring
    mutable std::mutex mutex_;
    bool accepting_ = false;    // the handler drops samples while false (before start, after stop)
    sampleRing<gyro_sample, RING_SIZE> gyro_ring_;
    sampleRing<accel_sample, RING_SIZE> accel_ring_;
};
