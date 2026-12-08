#include "../../src/drivers/mavlink/mavlinkDriver.h"
#include "config.h"

#include <algorithm>
#include <chrono>
#include <csignal>
#include <cstdint>
#include <cstdlib>
#include <iomanip>
#include <iostream>
#include <limits>
#include <mutex>
#include <stdexcept>
#include <thread>

// Opens the MAVLink link, waits for the autopilot's HEARTBEAT, asks for HIGHRES_IMU at IMU_RATE_HZ, then
// prints the heartbeat and the measured gyro rate once a second for [seconds] (default 10, Ctrl-C ends
// early). On exit it puts HIGHRES_IMU back to the autopilot's default rate and prints the link counters
// and the HIGHRES_IMU timing: intervals in PX4 time, and how much the arrival time on this computer
// wanders against it (serial latency jitter).

namespace {

constexpr double DEFAULT_SECONDS = 10.0;
constexpr int IMU_RATE_HZ = 1000;
constexpr std::int32_t IMU_INTERVAL_US = 1000000 / IMU_RATE_HZ;
// time for PX4 to switch to the new rate before measuring
constexpr auto SETTLE_TIME = std::chrono::milliseconds(500);

volatile std::sig_atomic_t interrupted = 0;

void onInterrupt(int) {
    interrupted = 1;
}

// Written by the driver's receive thread, read by main.
struct heartbeat_stats {
    std::mutex mutex;
    std::uint64_t count = 0;
    std::uint32_t system = 0;
    std::uint8_t component = 0;
    mavlink_heartbeat_t last{};
};

struct imu_stats {
    std::mutex mutex;
    std::uint64_t count = 0;
    std::uint64_t first_px4_us = 0;
    std::uint64_t last_px4_us = 0;
    std::uint64_t last_host_ns = 0;
    std::uint64_t min_interval_us = std::numeric_limits<std::uint64_t>::max();
    std::uint64_t max_interval_us = 0;
    // intervals longer than 1.5x the requested one: samples PX4 didn't send or the link lost
    std::uint64_t gaps = 0;
    std::uint64_t max_host_interval_us = 0;
    // host arrival time minus PX4 time; its spread is the latency jitter (the offset itself is meaningless)
    std::int64_t min_offset_us = std::numeric_limits<std::int64_t>::max();
    std::int64_t max_offset_us = std::numeric_limits<std::int64_t>::min();
    float gyro[3] = {0.0f, 0.0f, 0.0f};

    void reset() {
        count = 0;
        min_interval_us = std::numeric_limits<std::uint64_t>::max();
        max_interval_us = 0;
        gaps = 0;
        max_host_interval_us = 0;
        min_offset_us = std::numeric_limits<std::int64_t>::max();
        max_offset_us = std::numeric_limits<std::int64_t>::min();
    }
};

heartbeat_stats heartbeats;
imu_stats imu;

void onHeartbeat(const mavlink_message_t& message, std::uint64_t) {
    mavlink_heartbeat_t heartbeat;
    mavlink_msg_heartbeat_decode(&message, &heartbeat);
    if (heartbeat.autopilot == MAV_AUTOPILOT_INVALID) {
        return;  // a GCS or another companion, not the flight controller
    }
    std::lock_guard<std::mutex> lock(heartbeats.mutex);
    ++heartbeats.count;
    heartbeats.system = message.sysid;
    heartbeats.component = message.compid;
    heartbeats.last = heartbeat;
}

void onHighresImu(const mavlink_message_t& message, std::uint64_t host_time_ns) {
    mavlink_highres_imu_t sample;
    mavlink_msg_highres_imu_decode(&message, &sample);
    constexpr std::uint16_t GYRO_FIELDS = HIGHRES_IMU_UPDATED_XGYRO | HIGHRES_IMU_UPDATED_YGYRO | HIGHRES_IMU_UPDATED_ZGYRO;
    if ((sample.fields_updated & GYRO_FIELDS) != GYRO_FIELDS) {
        return;
    }

    std::lock_guard<std::mutex> lock(imu.mutex);
    if (imu.count == 0) {
        imu.first_px4_us = sample.time_usec;
    } else if (sample.time_usec > imu.last_px4_us) {
        const std::uint64_t interval = sample.time_usec - imu.last_px4_us;
        imu.min_interval_us = std::min(imu.min_interval_us, interval);
        imu.max_interval_us = std::max(imu.max_interval_us, interval);
        if (interval * 2 > static_cast<std::uint64_t>(IMU_INTERVAL_US) * 3) {
            ++imu.gaps;
        }
        imu.max_host_interval_us = std::max(imu.max_host_interval_us, (host_time_ns - imu.last_host_ns) / 1000);
    }
    const std::int64_t offset = static_cast<std::int64_t>(host_time_ns / 1000) - static_cast<std::int64_t>(sample.time_usec);
    imu.min_offset_us = std::min(imu.min_offset_us, offset);
    imu.max_offset_us = std::max(imu.max_offset_us, offset);
    imu.last_px4_us = sample.time_usec;
    imu.last_host_ns = host_time_ns;
    imu.gyro[0] = sample.xgyro;
    imu.gyro[1] = sample.ygyro;
    imu.gyro[2] = sample.zgyro;
    ++imu.count;
}

void printSecond(int second, std::uint64_t imu_in_second) {
    std::uint64_t heartbeat_count;
    mavlink_heartbeat_t heartbeat;
    float gyro[3];
    {
        std::lock_guard<std::mutex> lock(heartbeats.mutex);
        heartbeat_count = heartbeats.count;
        heartbeat = heartbeats.last;
    }
    {
        std::lock_guard<std::mutex> lock(imu.mutex);
        std::copy(imu.gyro, imu.gyro + 3, gyro);
    }
    const bool armed = (heartbeat.base_mode & MAV_MODE_FLAG_SAFETY_ARMED) != 0;
    std::cout << std::setw(4) << second << " s  heartbeats " << heartbeat_count
              << (armed ? " (armed" : " (disarmed") << ", status " << static_cast<int>(heartbeat.system_status) << ")"
              << "  HIGHRES_IMU " << std::setw(4) << imu_in_second << " Hz  gyro "
              << std::showpos << std::fixed << std::setprecision(3)
              << gyro[0] << ' ' << gyro[1] << ' ' << gyro[2] << " rad/s"
              << std::noshowpos << std::defaultfloat << std::endl;
}

void printSummary(const MavlinkDriver& driver) {
    std::cout << "\nlink: " << driver.receivedCount() << " messages received, " << driver.droppedCount()
              << " lost (autopilot sequence gaps), " << driver.badChecksumCount() << " bad checksums, "
              << driver.unknownCount() << " not in the common dialect, " << driver.txDroppedCount()
              << " sends dropped" << std::endl;

    std::lock_guard<std::mutex> lock(imu.mutex);
    if (imu.count < 2) {
        std::cout << "HIGHRES_IMU: " << imu.count << " samples, nothing to time" << std::endl;
        return;
    }
    const double span_s = static_cast<double>(imu.last_px4_us - imu.first_px4_us) * 1e-6;
    std::cout << std::fixed << std::setprecision(1)
              << "HIGHRES_IMU: " << imu.count << " samples, " << static_cast<double>(imu.count - 1) / span_s
              << " Hz over " << span_s << " s of PX4 time (requested " << IMU_RATE_HZ << ")\n"
              << "  PX4 interval min " << imu.min_interval_us << " / max " << imu.max_interval_us << " us, "
              << imu.gaps << " gaps > " << IMU_INTERVAL_US * 3 / 2 << " us\n"
              << "  arrival: longest wait between samples " << imu.max_host_interval_us
              << " us, latency jitter (spread of arrival - PX4 time) " << imu.max_offset_us - imu.min_offset_us
              << " us" << std::defaultfloat << std::endl;
}

// Parses a positive number. Returns false if it isn't one.
bool parsePositive(const char* text, double& value) {
    char* end = nullptr;
    value = std::strtod(text, &end);
    return end != text && *end == '\0' && value > 0.0;
}

} // namespace

int main(int argc, char* argv[]) {
    double baud = mavlinkConfig::DEFAULT_BAUD;
    double seconds = DEFAULT_SECONDS;
    if (argc < 2 || argc > 4 || (argc >= 3 && !parsePositive(argv[2], baud)) ||
        (argc == 4 && !parsePositive(argv[3], seconds))) {
        std::cerr << "usage: " << argv[0] << " <serial-device> [baud, default " << mavlinkConfig::DEFAULT_BAUD
                  << "] [seconds, default " << DEFAULT_SECONDS << "]\n";
        return 1;
    }
    std::signal(SIGINT, onInterrupt);

    try {
        MavlinkDriver driver;
        driver.initialize(argv[1], static_cast<int>(baud));
        driver.addHandler(MAVLINK_MSG_ID_HEARTBEAT, onHeartbeat);
        driver.addHandler(MAVLINK_MSG_ID_HIGHRES_IMU, onHighresImu);

        std::cout << "waiting for the autopilot's heartbeat on " << argv[1] << " at " << baud << " baud" << std::endl;
        driver.start();
        std::cout << "autopilot: system " << driver.targetSystem() << ", component "
                  << static_cast<int>(driver.targetComponent()) << std::endl;

        bool imu_requested = false;
        try {
            driver.setMessageInterval(MAVLINK_MSG_ID_HIGHRES_IMU, IMU_INTERVAL_US);
            imu_requested = true;
            std::cout << "HIGHRES_IMU at " << IMU_RATE_HZ << " Hz accepted" << std::endl;
        } catch (const std::runtime_error& error) {
            // keep going: the heartbeat part of the test still works
            std::cout << error.what() << "; measuring whatever arrives" << std::endl;
        }
        std::this_thread::sleep_for(SETTLE_TIME);
        {
            std::lock_guard<std::mutex> lock(imu.mutex);
            imu.reset();
        }

        const auto start = std::chrono::steady_clock::now();
        const auto end = start + std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                                     std::chrono::duration<double>(seconds));
        auto next_print = start + std::chrono::seconds(1);
        std::uint64_t imu_printed = 0;
        int second = 0;
        while (!interrupted && std::chrono::steady_clock::now() < end) {
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
            driver.checkReceiver();
            if (std::chrono::steady_clock::now() >= next_print) {
                next_print += std::chrono::seconds(1);
                std::uint64_t imu_count;
                {
                    std::lock_guard<std::mutex> lock(imu.mutex);
                    imu_count = imu.count;
                }
                printSecond(++second, imu_count - imu_printed);
                imu_printed = imu_count;
            }
        }

        if (imu_requested) {
            try {
                driver.setMessageInterval(MAVLINK_MSG_ID_HIGHRES_IMU, 0);
            } catch (const std::runtime_error& error) {
                std::cout << "could not restore HIGHRES_IMU's default rate: " << error.what() << std::endl;
            }
        }
        printSummary(driver);
        driver.stop();
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
