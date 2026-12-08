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

// Logs raw EVT2.1 camera buffers to a file from a background thread. Works like writeHistograms.
//
// tryWrite() copies one camera buffer (a "frame") into a preallocated ring of slots and returns
// immediately. The writer thread drains the ring to disk. Only the ring is shared between the
// threads, so the camera pipeline stays single-threaded.
//
// File layout: no header and no per-buffer framing, just the EVT2.1 words of every buffer back to
// back (64-bit little-endian), i.e. a raw EVT2.1 recording like write_evt21_to_file's log.raw.
// Evt21StreamerFromFile replays it. A dropped buffer leaves a TIME_HIGH jump in the file.
class writeEVT21{
    public:
    // the largest camera buffer: 32,768 bytes (1024 x 32) = 4,096 words
    static constexpr size_t SLOT_WORDS = 4096;
    // 128 slots of 32 KB = 4 MB: ~0.13 s of camera buffers at the densest (~1 ms per buffer),
    // seconds in a static scene
    static constexpr size_t SLOT_COUNT = 128;

    // One slot in the ring; only the first word_count words go to the file.
    struct evt21_slot {
        size_t word_count;
        evt21_word words[SLOT_WORDS];
    };

    writeEVT21() = default;
    ~writeEVT21();

    // non-copyable, owns a file, a thread and 4 MB of slots
    writeEVT21(const writeEVT21&) = delete;
    writeEVT21& operator=(const writeEVT21&) = delete;

    // creates (or truncates) the file at path and allocates the ring once.
    // Calls stop() first, so it is safe to call twice. Throws std::system_error
    // if the file cannot be opened.
    void initialize(const std::string& path);

    // starts the writer thread. Throws std::logic_error if not initialized or
    // already started.
    void start();

    // writes every buffer already queued, joins the writer thread, syncs and
    // closes the file. Initialize again before restarting.
    void stop() noexcept;

    // copies the first word_count words of buffer (from Evt21Streamer::getBuffer() and
    // wordCount()) into a free slot for the writer thread, so the buffer can be released
    // straight away. Never blocks on the disk: returns false and counts a drop if every slot is
    // full. Throws std::logic_error if the writer isn't started, std::invalid_argument if
    // word_count is more than SLOT_WORDS. Rethrows the writer thread's error if a write failed.
    bool tryWrite(const evt21_buffer& buffer, size_t word_count);

    // buffers written to the file so far
    size_t writtenCount() const noexcept { return written_count_.load(); }

    // buffers dropped because the ring was full
    size_t droppedCount() const noexcept { return dropped_count_; }

    private:
    // writer thread: waits for full slots and writes them to the file
    void writerLoop();

    int fd_ = -1;
    std::thread writer_;

    // the ring, allocated once in initialize()
    std::unique_ptr<evt21_slot[]> slots_;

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
