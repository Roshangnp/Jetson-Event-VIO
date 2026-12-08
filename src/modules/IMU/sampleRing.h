#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

// Fixed-size FIFO of samples, stored inline (no allocation). When full, push() overwrites the
// oldest sample and counts it as dropped. Not thread-safe: the owner locks around it.
template <typename Sample, std::size_t Size>
class sampleRing {
public:
    void push(const Sample& sample) {
        samples_[(first_ + count_) % Size] = sample;
        if (count_ < Size) {
            ++count_;
        } else {
            first_ = (first_ + 1) % Size;
            ++dropped_;
        }
    }

    // takes the oldest sample; false if empty
    bool pop(Sample& sample) {
        if (count_ == 0) {
            return false;
        }
        sample = samples_[first_];
        first_ = (first_ + 1) % Size;
        --count_;
        return true;
    }

    void clear() {
        first_ = 0;
        count_ = 0;
        dropped_ = 0;
    }

    std::size_t size() const { return count_; }
    std::uint64_t droppedCount() const { return dropped_; }

private:
    std::array<Sample, Size> samples_{};
    std::size_t first_ = 0;    // index of the oldest sample
    std::size_t count_ = 0;
    std::uint64_t dropped_ = 0;
};
