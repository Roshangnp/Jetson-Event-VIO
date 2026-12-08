#include <chrono>
#include <csignal>
#include <cstdint>
#include <cstdlib>
#include <exception>
#include <iomanip>
#include <iostream>
#include <stdexcept>

#include "config.h"
#include "types.h"
#include "evt21Decoder.h"
#include "evt21Streamer.h"
#include "imu_mavlink.h"
#include "writeEVT21.h"
#include "writeIMU.h"

// Records the camera's raw EVT2.1 stream and the flight controller's IMU (HIGHRES_IMU through
// imu_mavlink) at the same time: from <start-seconds> after the program starts, for
// <record-seconds> (Ctrl-C ends early). Camera buffers and IMU samples before that are read and
// discarded, which also skips the camera's startup burst and blackout (keep start-seconds >= ~3).
//
// Output: ./evt21_recording.raw (raw EVT2.1, replayable with Evt21StreamerFromFile) and
// ./imu_recording.bin (writeIMU records: gyro + accel, PX4 time and Jetson CLOCK_MONOTONIC time).
// The camera's timestamps are in its own clock: nothing in the files ties them to the IMU's yet.

namespace {

using clock_type = std::chrono::steady_clock;

volatile std::sig_atomic_t interrupted = 0;

void onInterrupt(int) {
    interrupted = 1;
}

// Parses a non-negative number. Returns false if it isn't one.
bool parseSeconds(const char* text, double& value) {
    char* end = nullptr;
    value = std::strtod(text, &end);
    return end != text && *end == '\0' && value >= 0.0;
}

clock_type::duration seconds(double s) {
    return std::chrono::duration_cast<clock_type::duration>(std::chrono::duration<double>(s));
}

// Counts TIME_HIGH ticks missing from the recorded stream: the reliable sign that the camera
// driver lost data (it does so without V4L2 sequence gaps).
struct time_high_tracker {
    bool has_last = false;
    std::size_t last = 0;
    std::uint64_t jumps = 0;
    std::uint64_t missing_ticks = 0;

    void scan(const evt21_buffer buffer, std::size_t word_count) {
        for (std::size_t i = 0; i < word_count; ++i) {
            if (get_evt21_word_type(buffer[i]) != evt21_type::TIME_HIGH) {
                continue;
            }
            const std::size_t time_high = get_time_high(buffer[i]);
            if (has_last) {
                const std::size_t ticks = get_time_high_duration(last, time_high);
                if (ticks > 1) {
                    ++jumps;
                    missing_ticks += ticks - 1;
                }
            }
            last = time_high;
            has_last = true;
        }
    }
};

} // namespace

int main(int argc, char* argv[]) {
    double start_s = 0.0;
    double record_s = 0.0;
    double baud = mavlinkConfig::DEFAULT_BAUD;
    if (argc < 6 || argc > 7 || !parseSeconds(argv[4], start_s) || !parseSeconds(argv[5], record_s) ||
        record_s == 0.0 || (argc == 7 && (!parseSeconds(argv[6], baud) || baud == 0.0))) {
        std::cerr << "usage: " << argv[0] << " <video-device> <sensor-device> <serial-device> <start-seconds>"
                  << " <record-seconds> [baud, default " << mavlinkConfig::DEFAULT_BAUD << "]\n"
                  << "  on the Jetson: " << argv[0] << " /dev/video0 /dev/v4l-subdev3 /dev/ttyTHS1 3 10\n";
        return 1;
    }
    const auto program_start = clock_type::now();
    const auto record_start = program_start + seconds(start_s);
    const auto record_end = record_start + seconds(record_s);
    std::signal(SIGINT, onInterrupt);

    try {
        // the imu is declared before the driver: the driver's receive thread calls into it
        imu_mavlink imu;
        MavlinkDriver driver;
        Evt21Streamer streamer;
        writeEVT21 evt21_writer;
        writeIMU imu_writer;
        evt21_writer.initialize("./evt21_recording.raw");
        imu_writer.initialize("./imu_recording.bin");

        driver.initialize(argv[3], static_cast<int>(baud));
        imu.initialize(driver);
        std::cout << "waiting for the autopilot's heartbeat on " << argv[3] << std::endl;
        driver.start();
        imu.start();
        std::cout << "IMU started; starting the camera" << std::endl;

        streamer.initialize(argv[1], argv[2]);
        streamer.start();
        evt21_writer.start();
        imu_writer.start();
        std::cout << "camera started after " << std::fixed << std::setprecision(1)
                  << std::chrono::duration<double>(clock_type::now() - program_start).count()
                  << " s; recording from " << start_s << " s to " << start_s + record_s << " s"
                  << std::defaultfloat << std::endl;

        bool recording = false;
        std::uint64_t camera_buffers = 0;
        std::uint64_t camera_timeouts = 0;
        std::uint64_t unpaired_imu = 0;
        time_high_tracker time_high;
        std::uint64_t imu_dropped_before = 0;

        for (;;) {
            const auto now = clock_type::now();
            if (interrupted || now >= record_end) {
                break;
            }
            if (!recording && now >= record_start) {
                recording = true;
                imu_dropped_before = imu.droppedSampleCount();
                std::cout << "recording" << std::endl;
            }

            // camera: one buffer per pass (waits up to cameraConfig::BUFFER_TIMEOUT_MS)
            evt21_buffer buffer = streamer.getBuffer();
            if (buffer == nullptr) {
                if (recording) {
                    ++camera_timeouts;
                }
            } else {
                if (recording) {
                    const std::size_t word_count = streamer.wordCount();
                    evt21_writer.tryWrite(buffer, word_count);
                    time_high.scan(buffer, word_count);
                    ++camera_buffers;
                }
                streamer.releaseBuffer();
            }

            // IMU: everything that arrived meanwhile. imu_mavlink fills both rings from the same
            // HIGHRES_IMU messages, so gyro and accel come out in pairs.
            gyro_sample gyro;
            accel_sample accel;
            while (imu.getGyroSample(gyro)) {
                if (!imu.getAccelSample(accel)) {
                    ++unpaired_imu;
                    continue;
                }
                if (recording) {
                    imu_writer.tryWrite(gyro, accel);
                }
            }
            while (imu.getAccelSample(accel)) {
                ++unpaired_imu;
            }
            driver.checkReceiver();
        }

        const double recorded_s = recording
            ? std::chrono::duration<double>(clock_type::now() - record_start).count() : 0.0;
        const std::uint64_t imu_overwritten = imu.droppedSampleCount() - imu_dropped_before;
        const std::uint64_t camera_dropped = streamer.droppedBufferCount();
        imu.stop();
        streamer.stop();
        evt21_writer.stop();
        imu_writer.stop();

        std::cout << std::fixed << std::setprecision(1)
                  << "\nrecorded " << recorded_s << " s" << (interrupted ? " (interrupted)" : "") << "\n"
                  << "camera: " << camera_buffers << " buffers, " << evt21_writer.writtenCount() << " written, "
                  << evt21_writer.droppedCount() << " dropped by the writer, " << camera_timeouts
                  << " timeouts, " << camera_dropped << " V4L2 sequence gaps since start\n"
                  << "  TIME_HIGH: " << time_high.jumps << " jumps, " << time_high.missing_ticks
                  << " ticks missing (" << static_cast<double>(time_high.missing_ticks) * 64e-3
                  << " ms of camera data lost)\n"
                  << "IMU: " << imu_writer.writtenCount() << " written ("
                  << (recorded_s > 0 ? static_cast<double>(imu_writer.writtenCount()) / recorded_s : 0.0)
                  << " Hz), " << imu_writer.droppedCount() << " dropped by the writer, " << imu_overwritten
                  << " overwritten in imu_mavlink's rings, " << unpaired_imu << " unpaired samples\n"
                  << "link: " << driver.receivedCount() << " messages, " << driver.droppedCount() << " lost, "
                  << driver.badChecksumCount() << " bad checksums\n"
                  << "files: ./evt21_recording.raw, ./imu_recording.bin" << std::defaultfloat << std::endl;
        driver.stop();
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
    return 0;
}
