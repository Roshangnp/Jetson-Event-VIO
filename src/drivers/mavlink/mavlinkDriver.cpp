#include "mavlinkDriver.h"

#include <cerrno>
#include <chrono>
#include <fcntl.h>
#include <poll.h>
#include <stdexcept>
#include <string>
#include <sys/ioctl.h>
#include <system_error>
#include <termios.h>
#include <time.h>
#include <unistd.h>

#include "config.h"

namespace {

using Clock = std::chrono::steady_clock;

// Throws std::system_error carrying the current errno.
[[noreturn]] void fail(const char* operation) {
    throw std::system_error(errno, std::generic_category(), operation);
}

speed_t toSpeed(int baud) {
    switch (baud) {
    case 57600:   return B57600;
    case 115200:  return B115200;
    case 230400:  return B230400;
    case 460800:  return B460800;
    case 500000:  return B500000;
    case 921600:  return B921600;
    case 1000000: return B1000000;
    case 1500000: return B1500000;
    case 2000000: return B2000000;
    case 3000000: return B3000000;
    default:
        throw std::invalid_argument("unsupported baud rate " + std::to_string(baud));
    }
}

std::uint64_t monotonicNs() {
    timespec now{};
    ::clock_gettime(CLOCK_MONOTONIC, &now);
    return static_cast<std::uint64_t>(now.tv_sec) * 1000000000ULL + static_cast<std::uint64_t>(now.tv_nsec);
}

void closeFd(int& fd) noexcept {
    if (fd != -1) {
        (void)::close(fd);
        fd = -1;
    }
}

} // namespace

MavlinkDriver::~MavlinkDriver() {
    stop();
}

void MavlinkDriver::initialize(const std::string& device, int baud) {
    // Calling initialize() twice must not leak the previous port or thread.
    stop();
    const speed_t speed = toSpeed(baud);

    try {
        // Nonblocking: the receive thread poll()s, and send() must never wait on a full link.
        fd_ = ::open(device.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
        if (fd_ == -1) {
            fail("open serial port");
        }

        termios options{};
        if (::tcgetattr(fd_, &options) == -1) {
            fail("tcgetattr");
        }
        // raw bytes: no echo, no line editing, no CR/LF translation, 8N1
        ::cfmakeraw(&options);
        options.c_cflag |= CLOCAL | CREAD;
        options.c_cflag &= ~(CSTOPB | CRTSCTS);
        options.c_cc[VMIN] = 0;
        options.c_cc[VTIME] = 0;
        if (::cfsetispeed(&options, speed) == -1 || ::cfsetospeed(&options, speed) == -1) {
            fail("cfsetspeed");
        }
        if (::tcsetattr(fd_, TCSANOW, &options) == -1) {
            fail("tcsetattr");
        }
        // bytes received before now would only be a partial frame and old messages
        (void)::tcflush(fd_, TCIOFLUSH);

        int wake[2];
        if (::pipe(wake) == -1) {
            fail("pipe");
        }
        wake_read_fd_ = wake[0];
        wake_write_fd_ = wake[1];
        for (int fd : wake) {
            if (::fcntl(fd, F_SETFD, FD_CLOEXEC) == -1 || ::fcntl(fd, F_SETFL, O_NONBLOCK) == -1) {
                fail("fcntl wake pipe");
            }
        }
    } catch (...) {
        stop();
        throw;
    }

    handlers_.clear();
    rx_buffer_ = {};
    rx_status_ = {};
    rx_has_target_ = false;
    has_rx_sequence_ = false;
    tx_status_ = {};
    has_target_ = false;
    target_system_ = 0;
    target_component_ = 0;
    ack_count_ = 0;
    receiver_error_ = nullptr;
    received_count_ = 0;
    dropped_count_ = 0;
    bad_checksum_count_ = 0;
    unknown_count_ = 0;
    tx_dropped_count_ = 0;
}

void MavlinkDriver::addHandler(std::uint32_t message_id, Handler handler) {
    if (fd_ == -1) {
        throw std::logic_error("initialize the MAVLink driver before adding handlers");
    }
    if (running_) {
        throw std::logic_error("add MAVLink handlers before starting the driver");
    }
    handlers_[message_id].push_back(std::move(handler));
}

void MavlinkDriver::start() {
    if (fd_ == -1) {
        throw std::logic_error("initialize the MAVLink driver before starting it");
    }
    if (running_) {
        throw std::logic_error("MAVLink driver is already started");
    }
    stopping_ = false;
    receiver_ = std::thread(&MavlinkDriver::receiveLoop, this);
    running_ = true;

    std::exception_ptr error;
    {
        std::unique_lock<std::mutex> lock(state_mutex_);
        const bool woke = state_changed_.wait_for(
            lock, std::chrono::milliseconds(mavlinkConfig::AUTOPILOT_TIMEOUT_MS),
            [this] { return has_target_ || receiver_error_; });
        if (receiver_error_) {
            error = receiver_error_;
        } else if (!woke) {
            error = std::make_exception_ptr(std::runtime_error(
                "no HEARTBEAT from an autopilot within " + std::to_string(mavlinkConfig::AUTOPILOT_TIMEOUT_MS) +
                " ms (check the port, the baud rate and PX4's MAV_x_CONFIG)"));
        }
    }
    if (error) {
        stop();
        std::rethrow_exception(error);
    }
}

void MavlinkDriver::stop() noexcept {
    if (receiver_.joinable()) {
        stopping_ = true;
        const char wake = 1;
        // can't fail in a way that matters: the pipe is empty, and a full one would already wake poll()
        [[maybe_unused]] const ssize_t written = ::write(wake_write_fd_, &wake, 1);
        receiver_.join();
    }
    running_ = false;
    closeFd(fd_);
    closeFd(wake_read_fd_);
    closeFd(wake_write_fd_);
}

bool MavlinkDriver::send(const mavlink_message_t& message) {
    checkReceiver();
    if (!running_) {
        throw std::logic_error("start the MAVLink driver before sending");
    }
    const mavlink_msg_entry_t* entry = mavlink_get_msg_entry(message.msgid);
    if (entry == nullptr) {
        throw std::logic_error("MAVLink message " + std::to_string(message.msgid) + " is not in the common dialect");
    }

    std::lock_guard<std::mutex> lock(tx_mutex_);
    // Re-finalize with the link's own sequence: the pack functions number messages per channel in a
    // static inside each source file, which isn't one sequence per link (and isn't thread-safe).
    mavlink_message_t frame = message;
    mavlink_finalize_message_buffer(&frame, frame.sysid, frame.compid, &tx_status_,
                                    entry->min_msg_len, entry->max_msg_len, entry->crc_extra);
    return writeFrame(frame);
}

void MavlinkDriver::setMessageInterval(std::uint32_t message_id, std::int32_t interval_us) {
    checkReceiver();
    if (!running_) {
        throw std::logic_error("start the MAVLink driver before sending commands");
    }
    std::lock_guard<std::mutex> command_lock(command_mutex_);
    const std::uint32_t system = targetSystem();
    const std::uint8_t component = targetComponent();

    for (int attempt = 0; attempt < mavlinkConfig::COMMAND_ATTEMPTS; ++attempt) {
        std::uint64_t seen_acks;
        {
            std::lock_guard<std::mutex> lock(state_mutex_);
            seen_acks = ack_count_;
        }
        {
            std::lock_guard<std::mutex> lock(tx_mutex_);
            mavlink_message_t command;
            // confirmation counts the retries; param7 0 = reply to the requester
            mavlink_msg_command_long_pack_status(
                mavlinkConfig::SYSTEM_ID, mavlinkConfig::COMPONENT_ID, &tx_status_, &command,
                static_cast<std::uint8_t>(system), component, MAV_CMD_SET_MESSAGE_INTERVAL,
                static_cast<std::uint8_t>(attempt), static_cast<float>(message_id),
                static_cast<float>(interval_us), 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
            // a dropped command is just retried
            (void)writeFrame(command);
        }

        const auto deadline = Clock::now() + std::chrono::milliseconds(mavlinkConfig::ACK_TIMEOUT_MS);
        std::unique_lock<std::mutex> lock(state_mutex_);
        while (state_changed_.wait_until(lock, deadline,
                                         [&] { return receiver_error_ || ack_count_ != seen_acks; })) {
            if (receiver_error_) {
                std::rethrow_exception(receiver_error_);
            }
            seen_acks = ack_count_;
            if (ack_command_ != MAV_CMD_SET_MESSAGE_INTERVAL || ack_result_ == MAV_RESULT_IN_PROGRESS) {
                continue;
            }
            if (ack_result_ == MAV_RESULT_ACCEPTED) {
                return;
            }
            throw std::runtime_error("autopilot rejected SET_MESSAGE_INTERVAL for message " +
                                     std::to_string(message_id) + " (MAV_RESULT " +
                                     std::to_string(ack_result_) + ")");
        }
    }
    throw std::runtime_error("no COMMAND_ACK for SET_MESSAGE_INTERVAL for message " + std::to_string(message_id) +
                             " after " + std::to_string(mavlinkConfig::COMMAND_ATTEMPTS) + " attempts");
}

void MavlinkDriver::checkReceiver() const {
    std::lock_guard<std::mutex> lock(state_mutex_);
    if (receiver_error_) {
        std::rethrow_exception(receiver_error_);
    }
}

std::uint32_t MavlinkDriver::targetSystem() const {
    std::lock_guard<std::mutex> lock(state_mutex_);
    return target_system_;
}

std::uint8_t MavlinkDriver::targetComponent() const {
    std::lock_guard<std::mutex> lock(state_mutex_);
    return target_component_;
}

void MavlinkDriver::receiveLoop() {
    try {
        const auto heartbeat_period = std::chrono::milliseconds(mavlinkConfig::HEARTBEAT_PERIOD_MS);
        auto next_heartbeat = Clock::now();
        std::uint8_t bytes[512];

        while (!stopping_) {
            auto now = Clock::now();
            if (now >= next_heartbeat) {
                sendHeartbeat();
                next_heartbeat += heartbeat_period;
                if (next_heartbeat <= now) {
                    next_heartbeat = now + heartbeat_period;
                }
            }

            // wake for data, for stop(), or for the next heartbeat (rounded up so it is due on waking)
            const int timeout_ms = static_cast<int>(
                std::chrono::duration_cast<std::chrono::milliseconds>(next_heartbeat - now).count()) + 1;
            pollfd ready[2] = {{fd_, POLLIN, 0}, {wake_read_fd_, POLLIN, 0}};
            const int poll_result = ::poll(ready, 2, timeout_ms);
            if (poll_result == -1) {
                if (errno == EINTR) {
                    continue;
                }
                fail("poll serial port");
            }
            if (ready[1].revents != 0) {
                break;
            }
            if (ready[0].revents & (POLLERR | POLLHUP | POLLNVAL)) {
                throw std::runtime_error("serial port failed or was disconnected");
            }
            if (!(ready[0].revents & POLLIN)) {
                continue;
            }

            const ssize_t count = ::read(fd_, bytes, sizeof(bytes));
            if (count == -1) {
                if (errno == EAGAIN || errno == EINTR) {
                    continue;
                }
                fail("read serial port");
            }
            const std::uint64_t host_time_ns = monotonicNs();
            for (ssize_t i = 0; i < count; ++i) {
                parseByte(bytes[i], host_time_ns);
            }
        }
    } catch (...) {
        {
            std::lock_guard<std::mutex> lock(state_mutex_);
            receiver_error_ = std::current_exception();
        }
        state_changed_.notify_all();
    }
}

void MavlinkDriver::parseByte(std::uint8_t byte, std::uint64_t host_time_ns) {
    // mavlink_frame_char_buffer rather than mavlink_parse_char: the parser state lives in this object
    // instead of the library's per-channel statics, and a bad frame is reported instead of swallowed.
    switch (mavlink_frame_char_buffer(&rx_buffer_, &rx_status_, byte, &rx_message_, nullptr)) {
    case MAVLINK_FRAMING_OK:
        ++received_count_;
        handleMessage(rx_message_, host_time_ns);
        break;

    case MAVLINK_FRAMING_BAD_CRC:
    case MAVLINK_FRAMING_BAD_SIGNATURE:
        // A message ID outside the dialect has no CRC_EXTRA, so its checksum always fails; its header
        // is still good, so it counts for the sequence.
        if (mavlink_get_msg_entry(rx_buffer_.msgid) == nullptr) {
            ++unknown_count_;
            trackSequence(rx_buffer_);
        } else {
            ++bad_checksum_count_;
        }
        // the same recovery mavlink_parse_char_buffer does
        rx_status_.msg_received = MAVLINK_FRAMING_INCOMPLETE;
        rx_status_.parse_state = MAVLINK_PARSE_STATE_IDLE;
        if (byte == MAVLINK_STX) {
            rx_status_.parse_state = MAVLINK_PARSE_STATE_GOT_STX;
            rx_buffer_.len = 0;
            mavlink_start_checksum(&rx_buffer_);
        }
        break;

    default:
        break;
    }
}

void MavlinkDriver::handleMessage(const mavlink_message_t& message, std::uint64_t host_time_ns) {
    if (message.msgid == MAVLINK_MSG_ID_HEARTBEAT && !rx_has_target_ &&
        mavlink_msg_heartbeat_get_autopilot(&message) != MAV_AUTOPILOT_INVALID) {
        // the first flight controller heard (a GCS or another companion reports MAV_AUTOPILOT_INVALID)
        rx_has_target_ = true;
        rx_target_system_ = message.sysid;
        rx_target_component_ = message.compid;
        {
            std::lock_guard<std::mutex> lock(state_mutex_);
            has_target_ = true;
            target_system_ = message.sysid;
            target_component_ = message.compid;
        }
        state_changed_.notify_all();
    }

    trackSequence(message);

    if (message.msgid == MAVLINK_MSG_ID_COMMAND_ACK && rx_has_target_ && message.sysid == rx_target_system_ &&
        message.compid == rx_target_component_) {
        mavlink_command_ack_t ack;
        mavlink_msg_command_ack_decode(&message, &ack);
        // target_system is an extension field: 0 when the sender leaves it out
        if (ack.target_system == 0 || ack.target_system == mavlinkConfig::SYSTEM_ID) {
            {
                std::lock_guard<std::mutex> lock(state_mutex_);
                ++ack_count_;
                ack_command_ = ack.command;
                ack_result_ = ack.result;
            }
            state_changed_.notify_all();
        }
    }

    const auto handlers = handlers_.find(message.msgid);
    if (handlers != handlers_.end()) {
        for (const Handler& handler : handlers->second) {
            handler(message, host_time_ns);
        }
    }
}

void MavlinkDriver::trackSequence(const mavlink_message_t& message) {
    if (!rx_has_target_ || message.sysid != rx_target_system_ || message.compid != rx_target_component_) {
        return;
    }
    if (has_rx_sequence_) {
        // 8-bit sequence: the gap wraps
        dropped_count_ += static_cast<std::uint8_t>(message.seq - last_rx_sequence_ - 1);
    }
    has_rx_sequence_ = true;
    last_rx_sequence_ = message.seq;
}

void MavlinkDriver::sendHeartbeat() {
    std::lock_guard<std::mutex> lock(tx_mutex_);
    mavlink_message_t heartbeat;
    mavlink_msg_heartbeat_pack_status(mavlinkConfig::SYSTEM_ID, mavlinkConfig::COMPONENT_ID, &tx_status_, &heartbeat,
                                      MAV_TYPE_ONBOARD_CONTROLLER, MAV_AUTOPILOT_INVALID, 0, 0, MAV_STATE_ACTIVE);
    (void)writeFrame(heartbeat);
}

bool MavlinkDriver::writeFrame(const mavlink_message_t& message) {
    std::uint8_t frame[MAVLINK_MAX_PACKET_LEN];
    const std::uint16_t length = mavlink_msg_to_send_buffer(frame, &message);

    // Some USB serial drivers don't support TIOCOUTQ; then only a full buffer (EAGAIN) drops.
    int queued = 0;
    if (::ioctl(fd_, TIOCOUTQ, &queued) == 0 && queued + length > mavlinkConfig::TX_QUEUE_LIMIT_BYTES) {
        ++tx_dropped_count_;
        return false;
    }

    const auto deadline = Clock::now() + std::chrono::milliseconds(mavlinkConfig::TX_WRITE_TIMEOUT_MS);
    std::uint16_t written = 0;
    while (written < length) {
        const ssize_t result = ::write(fd_, frame + written, length - written);
        if (result >= 0) {
            written += static_cast<std::uint16_t>(result);
            continue;
        }
        if (errno == EINTR) {
            continue;
        }
        if (errno != EAGAIN) {
            fail("write serial port");
        }
        // Nothing written yet: drop the whole message. Part written: finish it soon or drop the rest;
        // the receiver rejects the broken frame by its checksum and resyncs on the next start byte.
        const auto remaining = std::chrono::duration_cast<std::chrono::milliseconds>(deadline - Clock::now());
        if (written == 0 || remaining.count() <= 0) {
            ++tx_dropped_count_;
            return false;
        }
        pollfd ready{fd_, POLLOUT, 0};
        (void)::poll(&ready, 1, static_cast<int>(remaining.count()));
    }
    return true;
}
