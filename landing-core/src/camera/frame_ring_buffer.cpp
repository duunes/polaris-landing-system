#include "polaris/camera/frame_ring_buffer.hpp"

#include <algorithm>
#include <stdexcept>

namespace polaris::camera {

FrameRingBuffer::FrameRingBuffer(const std::size_t capacity) : capacity_(capacity) {
    if (capacity == 0) {
        throw std::invalid_argument("FrameRingBuffer capacity must be greater than zero");
    }
}

void FrameRingBuffer::push(Frame frame) {
    std::scoped_lock lock(mutex_);
    if (frames_.size() == capacity_) {
        frames_.pop_front();
    }
    frames_.push_back(std::move(frame));
}

std::optional<Frame> FrameRingBuffer::latest() const {
    std::scoped_lock lock(mutex_);
    if (frames_.empty()) {
        return std::nullopt;
    }
    return frames_.back();
}

std::optional<Frame> FrameRingBuffer::closestTo(
    const std::chrono::steady_clock::time_point target) const {
    std::scoped_lock lock(mutex_);
    if (frames_.empty()) {
        return std::nullopt;
    }
    const auto distance = [target](const Frame& frame) {
        const auto delta = frame.monotonic_time - target;
        return delta < decltype(delta)::zero() ? -delta : delta;
    };
    return *std::min_element(frames_.begin(), frames_.end(),
        [&](const Frame& a, const Frame& b) { return distance(a) < distance(b); });
}

std::size_t FrameRingBuffer::size() const {
    std::scoped_lock lock(mutex_);
    return frames_.size();
}

std::size_t FrameRingBuffer::capacity() const noexcept { return capacity_; }

}  // namespace polaris::camera
