#pragma once

#include <atomic>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

#include "types.h"

// Logs IMU samples to a binary file from a background thread. Works like writeHistograms.
//
// tryWrite() copies one gyro and one accel sample (a "frame"; imu_mavlink gets both from the same
// HIGHRES_IMU message) into a preallocated ring of slots and returns immediately. The writer
// thread drains the ring to disk. Only the ring is shared between the threads.
//
// File layout: no file header, just back-to-back 64-byte imu_records in native byte order
// (little-endian on Jetson), padding included (see the static_asserts below and the fileWriter
// README).
class writeIMU{
    public:
    // 1024 slots of 64 bytes = 64 KB: ~3 s at the ~320 Hz HIGHRES_IMU rate
    static constexpr size_t SLOT_COUNT = 1024;

    // One record on disk and one slot in the ring.
    struct imu_record {
        gyro_sample gyro;
        accel_sample accel;
    };

    writeIMU() = default;
    ~writeIMU();

    // non-copyable, owns a file and a thread
    writeIMU(const writeIMU&) = delete;
    writeIMU& operator=(const writeIMU&) = delete;

    // creates (or truncates) the file at path and allocates the ring once.
    // Calls stop() first, so it is safe to call twice. Throws std::system_error
    // if the file cannot be opened.
    void initialize(const std::string& path);

    // starts the writer thread. Throws std::logic_error if not initialized or
    // already started.
    void start();

    // writes every record already queued, joins the writer thread, syncs and
    // closes the file. Initialize again before restarting.
    void stop() noexcept;

    // copies gyro and accel into a free slot for the writer thread. Never blocks on the disk:
    // returns false and counts a drop if every slot is full. Throws std::logic_error if the
    // writer isn't started. Rethrows the writer thread's error if a write to the file failed.
    bool tryWrite(const gyro_sample& gyro, const accel_sample& accel);

    // records written to the file so far
    size_t writtenCount() const noexcept { return written_count_.load(); }

    // records dropped because the ring was full
    size_t droppedCount() const noexcept { return dropped_count_; }

    private:
    // writer thread: waits for full slots and writes them to the file
    void writerLoop();

    int fd_ = -1;
    std::thread writer_;

    // the ring, allocated once in initialize()
    std::unique_ptr<imu_record[]> slots_;

    // next slot tryWrite fills; only the pipeline thread touches it
    size_t head_ = 0;

    // everything below the mutex is guarded by it
    std::mutex mutex_;
    std::condition_variable slot_filled_;
    // next slot the writer thread writes
    size_t tail_ = 0;
    // slots filled and not yet written
    size_t filled_ = 0;
    // set by stop(); the writer thread drains the ring and exits
    bool stopping_ = false;
    // a write error from the writer thread, rethrown by tryWrite()
    std::exception_ptr writer_error_;

    // only the writer thread increments it; read from the pipeline thread
    std::atomic<size_t> written_count_{0};
    // only the pipeline thread touches it
    size_t dropped_count_ = 0;
};

// The on-disk layout is the in-memory layout, so a change to these types changes the file
// format. Update the fileWriter README's numpy dtype if any of these fail.
static_assert(sizeof(gyro_sample) == 32 && offsetof(gyro_sample, t_us) == 16 &&
              offsetof(gyro_sample, host_time_ns) == 24, "gyro_sample layout changed: update the IMU file format");
static_assert(sizeof(accel_sample) == 32 && offsetof(accel_sample, t_us) == 16 &&
              offsetof(accel_sample, host_time_ns) == 24, "accel_sample layout changed: update the IMU file format");
static_assert(sizeof(writeIMU::imu_record) == 64 && offsetof(writeIMU::imu_record, accel) == 32,
              "imu_record layout changed: update the IMU file format");
