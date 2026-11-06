#include "../../src/drivers/genx320/genx320Driver.h"
#include "../../src/drivers/genx320/v4l2Util.h"

#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <linux/videodev2.h>
#include <poll.h>
#include <stdexcept>

using v4l2_util::fail;
using v4l2_util::xioctl;

// Starts the camera, counts down for WARMUP_SECONDS, then captures raw EVT2.1
// words into ./log.raw for the requested time (default 5 s).
// Drives Genx320Driver directly (not Evt21Streamer) so the capture can stop
// on a deadline even when no buffers arrive.

namespace {

using Clock = std::chrono::steady_clock;

constexpr int WARMUP_SECONDS = 3;
constexpr double DEFAULT_RECORD_SECONDS = 5.0;

// Dequeues and requeues camera buffers until the deadline. Words go to `output`,
// or are thrown away when it is null, so the queue keeps moving during the
// countdown. Returns the number of bytes written.
std::uint64_t pumpBuffers(Genx320Driver& driver, Clock::time_point deadline, std::ofstream* output) {
    std::uint64_t bytes_written = 0;

    while (Clock::now() < deadline) {
        const auto remaining = deadline - Clock::now();
        const auto timeout = static_cast<int>(
            std::chrono::duration_cast<std::chrono::milliseconds>(remaining).count());
        if (timeout <= 0) {
            break;
        }

        pollfd ready{driver.fd(), POLLIN, 0};
        const int poll_result = ::poll(&ready, 1, timeout);
        if (poll_result == 0) {
            continue;
        }
        if (poll_result == -1) {
            fail("poll");
        }
        if (!(ready.revents & POLLIN)) {
            throw std::runtime_error("camera poll failed");
        }

        v4l2_buffer buffer = v4l2_util::makeBuffer();
        if (xioctl(driver.fd(), VIDIOC_DQBUF, &buffer) == -1) {
            if (errno == EAGAIN) {
                continue;
            }
            fail("VIDIOC_DQBUF");
        }

        const auto& mapped = driver.buffer(buffer.index);
        if (buffer.bytesused > mapped.size ||
            buffer.bytesused % sizeof(std::uint64_t) != 0) {
            throw std::runtime_error("camera returned an invalid EVT2.1 buffer");
        }

        if (output != nullptr) {
            output->write(static_cast<const char*>(mapped.data), buffer.bytesused);
            if (!*output) {
                throw std::runtime_error("could not write log.raw");
            }
            bytes_written += buffer.bytesused;
        }
        // Give the buffer back so the driver can fill it again.
        v4l2_util::queueBuffer(driver.fd(), buffer.index);
    }

    return bytes_written;
}

// Parses a positive, finite number of seconds. Returns false if it isn't one.
bool parseSeconds(const char* text, double& seconds) {
    char* end = nullptr;
    seconds = std::strtod(text, &end);
    return end != text && *end == '\0' && std::isfinite(seconds) && seconds > 0.0;
}

} // namespace

int main(int argc, char* argv[]) {
    double record_seconds = DEFAULT_RECORD_SECONDS;
    if (argc < 3 || argc > 4 || (argc == 4 && !parseSeconds(argv[3], record_seconds))) {
        std::cerr << "usage: " << argv[0]
                  << " <video-device> <sensor-device> [record-seconds, default "
                  << DEFAULT_RECORD_SECONDS << "]\n";
        return 1;
    }

    try {
        std::ofstream output("log.raw", std::ios::binary);
        if (!output) {
            throw std::runtime_error("could not open log.raw");
        }

        Genx320Driver driver;
        driver.initialize(argv[1], argv[2]);
        driver.start();

        auto deadline = Clock::now();
        for (int seconds_left = WARMUP_SECONDS; seconds_left > 0; --seconds_left) {
            std::cout << "recording in " << seconds_left << "..." << std::endl;
            deadline += std::chrono::seconds(1);
            pumpBuffers(driver, deadline, nullptr);
        }

        std::cout << "recording for " << record_seconds << " s" << std::endl;
        const auto record_time = std::chrono::duration_cast<Clock::duration>(
            std::chrono::duration<double>(record_seconds));
        const std::uint64_t bytes_written = pumpBuffers(driver, deadline + record_time, &output);

        output.close();
        if (!output) {
            throw std::runtime_error("could not write log.raw");
        }
        std::cout << "done: wrote " << bytes_written << " bytes to log.raw" << std::endl;
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
