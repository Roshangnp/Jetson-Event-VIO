#include "writeEVT21.h"

#include <cerrno>
#include <cstring>
#include <fcntl.h>
#include <stdexcept>
#include <system_error>
#include <unistd.h>

namespace {

// Throws std::system_error carrying the current errno.
[[noreturn]] void fail(const char* operation) {
    throw std::system_error(errno, std::generic_category(), operation);
}

// write() until every byte is written, retrying partial writes and EINTR.
void writeAll(int fd, const void* data, size_t bytes) {
    const char* next = static_cast<const char*>(data);
    while (bytes > 0) {
        const ssize_t result = ::write(fd, next, bytes);
        if (result == -1) {
            if (errno == EINTR) {
                continue;
            }
            fail("write EVT2.1 file");
        }
        next += result;
        bytes -= static_cast<size_t>(result);
    }
}

} // namespace

writeEVT21::~writeEVT21() {
    stop();
}

void writeEVT21::initialize(const std::string& path) {
    // Calling initialize() twice must not leak the previous file or thread.
    stop();

    fd_ = ::open(path.c_str(), O_WRONLY | O_CREAT | O_TRUNC | O_CLOEXEC, 0644);
    if (fd_ == -1) {
        fail("open EVT2.1 file");
    }

    // Allocated once and kept across stop() / initialize().
    if (!slots_) {
        slots_ = std::make_unique<evt21_slot[]>(SLOT_COUNT);
    }

    head_ = 0;
    tail_ = 0;
    filled_ = 0;
    stopping_ = false;
    writer_error_ = nullptr;
    written_count_ = 0;
    dropped_count_ = 0;
}

void writeEVT21::start() {
    if (fd_ == -1) {
        throw std::logic_error("initialize the EVT2.1 file before starting it");
    }
    if (writer_.joinable()) {
        throw std::logic_error("EVT2.1 writer is already started");
    }
    writer_ = std::thread(&writeEVT21::writerLoop, this);
}

void writeEVT21::stop() noexcept {
    if (writer_.joinable()) {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            stopping_ = true;
        }
        slot_filled_.notify_one();
        // The writer thread drains the ring before it exits.
        writer_.join();
    }

    if (fd_ != -1) {
        (void)::fdatasync(fd_);
        (void)::close(fd_);
        fd_ = -1;
    }
}

bool writeEVT21::tryWrite(const evt21_buffer& buffer, size_t word_count) {
    if (!writer_.joinable()) {
        throw std::logic_error("EVT2.1 writer is not started");
    }
    if (word_count > SLOT_WORDS) {
        throw std::invalid_argument("EVT2.1 buffer is larger than a writer slot");
    }

    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (writer_error_) {
            std::rethrow_exception(writer_error_);
        }
        if (filled_ == SLOT_COUNT) {
            ++dropped_count_;
            return false;
        }
    }

    // Copy outside the lock so the writer thread is never stalled by it. Slot
    // head_ is not filled, so the writer thread will not read it until it is
    // published below.
    evt21_slot& slot = slots_[head_];
    slot.word_count = word_count;
    std::memcpy(slot.words, buffer, word_count * sizeof(evt21_word));

    {
        std::lock_guard<std::mutex> lock(mutex_);
        head_ = (head_ + 1) % SLOT_COUNT;
        ++filled_;
    }
    slot_filled_.notify_one();
    return true;
}

void writeEVT21::writerLoop() {
    try {
        for (;;) {
            size_t index;
            {
                std::unique_lock<std::mutex> lock(mutex_);
                slot_filled_.wait(lock, [this] { return filled_ > 0 || stopping_; });
                if (filled_ == 0) {
                    // Stopping and the ring is drained.
                    return;
                }
                index = tail_;
            }

            // Write outside the lock so tryWrite() never waits on the disk.
            // Only the words the buffer held; the file is the raw EVT2.1 stream.
            writeAll(fd_, slots_[index].words, slots_[index].word_count * sizeof(evt21_word));

            {
                std::lock_guard<std::mutex> lock(mutex_);
                tail_ = (tail_ + 1) % SLOT_COUNT;
                --filled_;
            }
            ++written_count_;
        }
    } catch (...) {
        // Hand the error to the pipeline thread; tryWrite() rethrows it.
        std::lock_guard<std::mutex> lock(mutex_);
        writer_error_ = std::current_exception();
    }
}
