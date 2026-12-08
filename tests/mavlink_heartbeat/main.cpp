#include "../../src/drivers/mavlink/mavlinkDriver.h"
#include "../../src/modules/IMU/imu_mavlink.h"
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

// Opens the MAVLink link, waits for the autopilot's HEARTBEAT, starts an imu_mavlink (HIGHRES_IMU),
// then prints the heartbeat and the measured gyro rate once a second for [seconds] (default 10, Ctrl-C
// ends early). The IMU samples are read through the imu interface, as the VIO will read them. On exit it
// stops the imu (which puts HIGHRES_IMU back to the autopilot's default rate) and prints the link
// counters and the IMU timing: intervals in PX4 time, and how much the arrival time on this computer
// wanders against it (serial latency jitter).

namespace {

constexpr double DEFAULT_SECONDS = 10.0;
// PX4's IMU sample period (IMU_INTEG_RATE 400 Hz); a longer interval means a sample was skipped
constexpr std::uint64_t PX4_SAMPLE_PERIOD_US = 2500;
// how often main reads the rings (they hold imu_mavlink::RING_SIZE samples, ~1.6 s)
constexpr auto READ_PERIOD = std::chrono::milliseconds(50);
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

// Read and updated by main only.
struct imu_stats {
    std::uint64_t count = 0;
    std::uint64_t accel_count = 0;
    std::uint64_t first_px4_us = 0;
    std::uint64_t last_px4_us = 0;
    std::uint64_t last_host_ns = 0;
    std::uint64_t min_interval_us = std::numeric_limits<std::uint64_t>::max();
    std::uint64_t max_interval_us = 0;
    // intervals longer than 1.5 PX4 sample periods: samples PX4 didn't send or the link lost
    std::uint64_t gaps = 0;
    std::uint64_t max_host_interval_us = 0;
    // host arrival time minus PX4 time; its spread is the latency jitter (the offset itself is meaningless)
    std::int64_t min_offset_us = std::numeric_limits<std::int64_t>::max();
    std::int64_t max_offset_us = std::numeric_limits<std::int64_t>::min();
    gyro_sample last_gyro{};
    accel_sample last_accel{};

    void add(const gyro_sample& sample) {
        if (count == 0) {
            first_px4_us = sample.t_us;
        } else if (sample.t_us > last_px4_us) {
            const std::uint64_t interval = sample.t_us - last_px4_us;
            min_interval_us = std::min(min_interval_us, interval);
            max_interval_us = std::max(max_interval_us, interval);
            if (interval * 2 > PX4_SAMPLE_PERIOD_US * 3) {
                ++gaps;
            }
            max_host_interval_us = std::max(max_host_interval_us, (sample.host_time_ns - last_host_ns) / 1000);
        }
        const std::int64_t offset =
            static_cast<std::int64_t>(sample.host_time_ns / 1000) - static_cast<std::int64_t>(sample.t_us);
        min_offset_us = std::min(min_offset_us, offset);
        max_offset_us = std::max(max_offset_us, offset);
        last_px4_us = sample.t_us;
        last_host_ns = sample.host_time_ns;
        last_gyro = sample;
        ++count;
    }

    void add(const accel_sample& sample) {
        last_accel = sample;
        ++accel_count;
    }
};

// Takes every sample waiting in the rings.
void readImu(imu& source, imu_stats& stats) {
    gyro_sample gyro;
    while (source.getGyroSample(gyro)) {
        stats.add(gyro);
    }
    accel_sample accel;
    while (source.getAccelSample(accel)) {
        stats.add(accel);
    }
}

heartbeat_stats heartbeats;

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

void printSecond(int second, std::uint64_t imu_in_second, const imu_stats& stats) {
    std::uint64_t heartbeat_count;
    mavlink_heartbeat_t heartbeat;
    {
        std::lock_guard<std::mutex> lock(heartbeats.mutex);
        heartbeat_count = heartbeats.count;
        heartbeat = heartbeats.last;
    }
    const bool armed = (heartbeat.base_mode & MAV_MODE_FLAG_SAFETY_ARMED) != 0;
    const gyro_sample& g = stats.last_gyro;
    const accel_sample& a = stats.last_accel;
    std::cout << std::setw(4) << second << " s  heartbeats " << heartbeat_count
              << (armed ? " (armed" : " (disarmed") << ", status " << static_cast<int>(heartbeat.system_status) << ")"
              << "  IMU " << std::setw(4) << imu_in_second << " Hz  gyro "
              << std::showpos << std::fixed << std::setprecision(3) << g.x << ' ' << g.y << ' ' << g.z
              << " rad/s  accel " << std::setprecision(2) << a.x << ' ' << a.y << ' ' << a.z << " m/s^2"
              << std::noshowpos << std::defaultfloat << std::endl;
}

void printSummary(const MavlinkDriver& driver, const imu_stats& stats, std::uint64_t ring_overwrites) {
    std::cout << "\nlink: " << driver.receivedCount() << " messages received, " << driver.droppedCount()
              << " lost (autopilot sequence gaps), " << driver.badChecksumCount() << " bad checksums, "
              << driver.unknownCount() << " not in the common dialect, " << driver.txDroppedCount()
              << " sends dropped" << std::endl;

    if (stats.count < 2) {
        std::cout << "IMU: " << stats.count << " gyro samples, nothing to time" << std::endl;
        return;
    }
    const double span_s = static_cast<double>(stats.last_px4_us - stats.first_px4_us) * 1e-6;
    std::cout << std::fixed << std::setprecision(1)
              << "IMU (HIGHRES_IMU through imu_mavlink): " << stats.count << " gyro / " << stats.accel_count
              << " accel samples, " << static_cast<double>(stats.count - 1) / span_s << " Hz over " << span_s
              << " s of PX4 time, " << ring_overwrites << " overwritten in the rings\n"
              << "  PX4 interval min " << stats.min_interval_us << " / max " << stats.max_interval_us << " us, "
              << stats.gaps << " gaps > " << PX4_SAMPLE_PERIOD_US * 3 / 2 << " us\n"
              << "  arrival: longest wait between samples " << stats.max_host_interval_us
              << " us, latency jitter (spread of arrival - PX4 time) " << stats.max_offset_us - stats.min_offset_us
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
        // declared before the driver, so the driver (and its receive thread) is gone before the imu is
        imu_mavlink imu;
        MavlinkDriver driver;
        driver.initialize(argv[1], static_cast<int>(baud));
        driver.addHandler(MAVLINK_MSG_ID_HEARTBEAT, onHeartbeat);
        imu.initialize(driver);

        std::cout << "waiting for the autopilot's heartbeat on " << argv[1] << " at " << baud << " baud" << std::endl;
        driver.start();
        std::cout << "autopilot: system " << driver.targetSystem() << ", component "
                  << static_cast<int>(driver.targetComponent()) << std::endl;

        try {
            imu.start();
            std::cout << "HIGHRES_IMU requested every " << imu_mavlink::HIGHRES_IMU_INTERVAL_US << " us" << std::endl;
        } catch (const std::runtime_error& error) {
            // keep going: the heartbeat part of the test still works
            std::cout << error.what() << "; no IMU samples" << std::endl;
        }
        std::this_thread::sleep_for(SETTLE_TIME);
        imu_stats stats;
        readImu(imu, stats);
        stats = imu_stats{};  // drop what arrived while PX4 switched rates

        const auto start = std::chrono::steady_clock::now();
        const auto end = start + std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                                     std::chrono::duration<double>(seconds));
        auto next_print = start + std::chrono::seconds(1);
        std::uint64_t imu_printed = 0;
        int second = 0;
        while (!interrupted && std::chrono::steady_clock::now() < end) {
            std::this_thread::sleep_for(READ_PERIOD);
            driver.checkReceiver();
            readImu(imu, stats);
            if (std::chrono::steady_clock::now() >= next_print) {
                next_print += std::chrono::seconds(1);
                printSecond(++second, stats.count - imu_printed, stats);
                imu_printed = stats.count;
            }
        }

        const std::uint64_t dropped = imu.droppedSampleCount();  // stop() clears the rings and their count
        imu.stop();  // restores the autopilot's default HIGHRES_IMU rate
        printSummary(driver, stats, dropped);
        driver.stop();
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
