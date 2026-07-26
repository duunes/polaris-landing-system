#pragma once

#include "polaris/common/config.hpp"
#include "polaris/detector/beacon_detection.hpp"

#include <condition_variable>
#include <cstdint>
#include <mutex>
#include <opencv2/core/mat.hpp>
#include <stop_token>
#include <thread>

namespace polaris::web {

// Latest-only handoff: submit() never performs JPEG or filesystem I/O.
class DebugFramePublisher {
public:
    explicit DebugFramePublisher(common::WebDebugConfig config);
    ~DebugFramePublisher();
    DebugFramePublisher(const DebugFramePublisher&) = delete;
    DebugFramePublisher& operator=(const DebugFramePublisher&) = delete;

    void start();
    void stop();
    void submit(cv::Mat overlay, const detector::BeaconDetection& detection,
                double camera_fps, std::uint64_t dropped_frames);

private:
    struct Pending {
        cv::Mat overlay;
        detector::BeaconDetection detection;
        double camera_fps{};
        std::uint64_t dropped_frames{};
        std::uint64_t sequence{};
    };
    void run(std::stop_token token);
    void publish(const Pending& pending);

    common::WebDebugConfig config_;
    std::mutex mutex_;
    std::condition_variable_any condition_;
    Pending latest_;
    std::uint64_t submitted_sequence_{};
    std::jthread thread_;
};

}  // namespace polaris::web
