#pragma once

#include "polaris/camera/frame_ring_buffer.hpp"
#include "polaris/common/config.hpp"

#include <atomic>
#include <cstdint>
#include <memory>
#include <thread>

namespace polaris::camera {

class CameraService {
public:
    explicit CameraService(common::CameraConfig config);
    ~CameraService();
    CameraService(const CameraService&) = delete;
    CameraService& operator=(const CameraService&) = delete;

    bool start();
    void stop();
    [[nodiscard]] std::optional<Frame> latest() const;
    [[nodiscard]] std::optional<Frame> closestTo(
        std::chrono::steady_clock::time_point target) const;
    [[nodiscard]] std::uint64_t droppedFrames() const noexcept;
    [[nodiscard]] double measuredFps() const noexcept;
    [[nodiscard]] bool healthy() const noexcept;

private:
    void run(std::stop_token token);
    common::CameraConfig config_;
    FrameRingBuffer ring_;
    std::jthread thread_;
    std::atomic_bool healthy_{false};
    std::atomic_uint64_t dropped_frames_{0};
    std::atomic<double> measured_fps_{0.0};
};

}  // namespace polaris::camera
