#pragma once

#include "polaris/camera/frame.hpp"

#include <cstddef>
#include <deque>
#include <mutex>
#include <optional>

namespace polaris::camera {

// Frames own reference-counted cv::Mat storage. Readers receive a cheap header
// copy; CameraService never mutates an image after push().
class FrameRingBuffer {
public:
    explicit FrameRingBuffer(std::size_t capacity);
    void push(Frame frame);
    [[nodiscard]] std::optional<Frame> latest() const;
    [[nodiscard]] std::optional<Frame> closestTo(
        std::chrono::steady_clock::time_point target) const;
    [[nodiscard]] std::size_t size() const;
    [[nodiscard]] std::size_t capacity() const noexcept;

private:
    const std::size_t capacity_;
    mutable std::mutex mutex_;
    std::deque<Frame> frames_;
};

}  // namespace polaris::camera
