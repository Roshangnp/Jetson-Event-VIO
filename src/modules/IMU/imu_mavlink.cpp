#include "imu_mavlink.h"

#include <algorithm>
#include <stdexcept>

namespace {

constexpr std::uint16_t GYRO_FIELDS =
    HIGHRES_IMU_UPDATED_XGYRO | HIGHRES_IMU_UPDATED_YGYRO | HIGHRES_IMU_UPDATED_ZGYRO;
constexpr std::uint16_t ACCEL_FIELDS =
    HIGHRES_IMU_UPDATED_XACC | HIGHRES_IMU_UPDATED_YACC | HIGHRES_IMU_UPDATED_ZACC;

} // namespace

void imu_mavlink::initialize(MavlinkDriver& driver) {
    if (state_ != State::CLOSED) {
        throw std::logic_error("imu_mavlink is already initialized");
    }
    // throws std::logic_error if the driver isn't initialized or is already started
    driver.addHandler(MAVLINK_MSG_ID_HIGHRES_IMU,
                      [this](const mavlink_message_t& message, std::uint64_t host_time_ns) {
                          handleHighresImu(message, host_time_ns);
                      });
    driver_ = &driver;
    state_ = State::INITIALIZED;
}

void imu_mavlink::start() {
    if (state_ == State::CLOSED) {
        throw std::logic_error("initialize imu_mavlink before starting it");
    }
    if (state_ == State::STARTED) {
        throw std::logic_error("imu_mavlink is already started");
    }

    // blocks for the COMMAND_ACK; throws (and leaves the state alone) if the autopilot refuses
    driver_->setMessageInterval(MAVLINK_MSG_ID_HIGHRES_IMU, HIGHRES_IMU_INTERVAL_US);

    std::lock_guard<std::mutex> lock(mutex_);
    gyro_ring_.clear();
    accel_ring_.clear();
    accepting_ = true;
    state_ = State::STARTED;
}

void imu_mavlink::stop() noexcept {
    if (state_ != State::STARTED) {
        return;
    }
    {
        std::lock_guard<std::mutex> lock(mutex_);
        accepting_ = false;
        gyro_ring_.clear();
        accel_ring_.clear();
    }
    state_ = State::INITIALIZED;

    try {
        driver_->setMessageInterval(MAVLINK_MSG_ID_HIGHRES_IMU, 0);  // the autopilot's default rate
    } catch (...) {
        // the link may be gone or the driver already stopped; PX4 forgets the rate on reboot anyway
    }
}

bool imu_mavlink::getGyroSample(gyro_sample& sample) {
    std::lock_guard<std::mutex> lock(mutex_);
    return gyro_ring_.pop(sample);
}

bool imu_mavlink::getAccelSample(accel_sample& sample) {
    std::lock_guard<std::mutex> lock(mutex_);
    return accel_ring_.pop(sample);
}

std::uint64_t imu_mavlink::droppedSampleCount() const {
    std::lock_guard<std::mutex> lock(mutex_);
    // both rings fill from the same messages, so count the worse one rather than the sum
    return std::max(gyro_ring_.droppedCount(), accel_ring_.droppedCount());
}

void imu_mavlink::handleHighresImu(const mavlink_message_t& message, std::uint64_t host_time_ns) {
    mavlink_highres_imu_t imu;
    mavlink_msg_highres_imu_decode(&message, &imu);

    std::lock_guard<std::mutex> lock(mutex_);
    if (!accepting_) {
        return;
    }
    if ((imu.fields_updated & GYRO_FIELDS) == GYRO_FIELDS) {
        gyro_ring_.push({imu.xgyro, imu.ygyro, imu.zgyro, imu.time_usec, host_time_ns});
    }
    if ((imu.fields_updated & ACCEL_FIELDS) == ACCEL_FIELDS) {
        accel_ring_.push({imu.xacc, imu.yacc, imu.zacc, imu.time_usec, host_time_ns});
    }
}
