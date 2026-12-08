#pragma once

#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <exception>
#include <functional>
#include <mutex>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

#include <common/mavlink.h>

// One MAVLink link to the flight controller over a serial port. Owns the port, a receive thread that
// parses every byte and hands each complete message to the handlers registered for its ID, the 1 Hz
// HEARTBEAT, and the sequence numbers of everything sent. Holds no message data itself: modules
// register handlers and keep their own rings.
//
// Lifecycle: initialize() -> addHandler()... -> start() -> send() / setMessageInterval() -> stop().
// Handlers run on the receive thread, so they must be quick (lock, copy, unlock) and must not call
// setMessageInterval(). Anything they point to must outlive stop().
class MavlinkDriver {
public:
    // host_time_ns: CLOCK_MONOTONIC when the read() that completed the message returned
    using Handler = std::function<void(const mavlink_message_t& message, std::uint64_t host_time_ns)>;

    MavlinkDriver() = default;
    ~MavlinkDriver();

    MavlinkDriver(const MavlinkDriver&) = delete;
    MavlinkDriver& operator=(const MavlinkDriver&) = delete;

    // Opens the serial port raw at baud (8N1, no flow control) and discards bytes already waiting.
    // Releases anything from a previous initialize() first, handlers included.
    void initialize(const std::string& device, int baud);

    // Calls handler for every message with this ID, from any system. Several handlers per ID are called
    // in the order added. Throws std::logic_error unless initialized and not started.
    void addHandler(std::uint32_t message_id, Handler handler);

    // Starts the receive thread and the heartbeat, then waits up to mavlinkConfig::AUTOPILOT_TIMEOUT_MS
    // for a HEARTBEAT from an autopilot, which becomes the target of commands. Throws std::runtime_error
    // (and stops) if none arrives.
    void start();

    // Joins the receive thread and closes the port. Initialize again before restarting.
    void stop() noexcept;

    // Sends a packed message (any mavlink_msg_*_pack variant; pack with mavlinkConfig::SYSTEM_ID and
    // COMPONENT_ID). The driver replaces the sequence number and checksum with its own, so the link has
    // one sequence. Never waits on a full link: returns false and counts the drop when the kernel's
    // transmit queue is past mavlinkConfig::TX_QUEUE_LIMIT_BYTES, or when a partly written frame doesn't
    // finish within TX_WRITE_TIMEOUT_MS. Thread-safe. Throws std::logic_error if not started or the
    // message isn't in the common dialect; rethrows a receive-thread error.
    bool send(const mavlink_message_t& message);

    // MAV_CMD_SET_MESSAGE_INTERVAL to the autopilot: interval_us between messages (2500 = 400 Hz),
    // 0 = the autopilot's default rate, -1 = stop sending it. Blocks until a COMMAND_ACK with
    // MAV_RESULT_ACCEPTED, retrying mavlinkConfig::COMMAND_ATTEMPTS times. Throws std::runtime_error if
    // rejected or never acknowledged. PX4 forgets the interval on reboot. Not from a handler.
    void setMessageInterval(std::uint32_t message_id, std::int32_t interval_us);

    // Rethrows the error that ended the receive thread (e.g. the port disappeared), if any.
    void checkReceiver() const;

    // the autopilot found by start()
    std::uint32_t targetSystem() const;
    std::uint8_t targetComponent() const;

    // messages received with a good checksum
    std::uint64_t receivedCount() const noexcept { return received_count_; }
    // gaps in the autopilot's sequence numbers: its messages lost on the way (corrupted or overrun)
    std::uint64_t droppedCount() const noexcept { return dropped_count_; }
    // frames with a known message ID and a bad checksum
    std::uint64_t badChecksumCount() const noexcept { return bad_checksum_count_; }
    // frames whose message ID isn't in the common dialect (their checksum can't be checked); dropped
    std::uint64_t unknownCount() const noexcept { return unknown_count_; }
    // messages send() (or the heartbeat) dropped
    std::uint64_t txDroppedCount() const noexcept { return tx_dropped_count_; }

private:
    void receiveLoop();
    void parseByte(std::uint8_t byte, std::uint64_t host_time_ns);
    void handleMessage(const mavlink_message_t& message, std::uint64_t host_time_ns);
    void trackSequence(const mavlink_message_t& message);
    void sendHeartbeat();
    // writes one finalized frame; tx_mutex_ must be held
    bool writeFrame(const mavlink_message_t& message);

    int fd_ = -1;
    // stop() writes a byte to wake the receive thread out of poll()
    int wake_read_fd_ = -1;
    int wake_write_fd_ = -1;

    std::thread receiver_;
    std::atomic<bool> running_{false};
    std::atomic<bool> stopping_{false};

    // filled before start(), read-only while the receive thread runs, so it needs no lock
    std::unordered_map<std::uint32_t, std::vector<Handler>> handlers_;

    // receive thread only: parser state and the copy of the target it compares sequences against
    mavlink_message_t rx_buffer_{};
    mavlink_status_t rx_status_{};
    mavlink_message_t rx_message_{};
    bool rx_has_target_ = false;
    std::uint32_t rx_target_system_ = 0;
    std::uint8_t rx_target_component_ = 0;
    bool has_rx_sequence_ = false;
    std::uint8_t last_rx_sequence_ = 0;

    // guards packing and writing, and the transmit sequence in tx_status_
    std::mutex tx_mutex_;
    mavlink_status_t tx_status_{};

    // one command waits for its COMMAND_ACK at a time
    std::mutex command_mutex_;

    // everything below the mutex is guarded by it; state_changed_ signals a new target, ack or error
    mutable std::mutex state_mutex_;
    std::condition_variable state_changed_;
    bool has_target_ = false;
    std::uint32_t target_system_ = 0;
    std::uint8_t target_component_ = 0;
    std::uint64_t ack_count_ = 0;
    std::uint16_t ack_command_ = 0;
    std::uint8_t ack_result_ = 0;
    std::exception_ptr receiver_error_;

    std::atomic<std::uint64_t> received_count_{0};
    std::atomic<std::uint64_t> dropped_count_{0};
    std::atomic<std::uint64_t> bad_checksum_count_{0};
    std::atomic<std::uint64_t> unknown_count_{0};
    std::atomic<std::uint64_t> tx_dropped_count_{0};
};
