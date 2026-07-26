#pragma once

#include <chrono>
#include <cstdint>
#include <opencv2/core/mat.hpp>

namespace polaris::camera {

struct Frame {
    std::uint64_t frame_id{};
    std::chrono::steady_clock::time_point monotonic_time;
    std::chrono::system_clock::time_point system_time;
    cv::Mat image;
};

}  // namespace polaris::camera
