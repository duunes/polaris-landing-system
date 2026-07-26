#pragma once

#include "polaris/detector/blob.hpp"

#include <Eigen/Core>
#include <cstddef>
#include <cstdint>
#include <opencv2/core/types.hpp>
#include <string>
#include <vector>

namespace polaris::detector {

struct BeaconDetection {
    std::uint64_t frame_id{};
    std::uint64_t capture_time_ns{};
    bool detected{false};
    double confidence{};
    cv::Point2d center_px;
    Eigen::Vector3d translation_camera_m{Eigen::Vector3d::Zero()};
    Eigen::Vector3d rotation_rpy_deg{Eigen::Vector3d::Zero()};
    double reprojection_error_px{};
    double processing_time_ms{};
    std::size_t candidate_blob_count{};
    std::size_t matched_led_count{};
    std::size_t rejected_blob_count{};
    bool temporal_used{false};
    std::size_t temporal_frame_count{};
    std::size_t visible_ring_count{};
    bool track_locked{false};
    bool coarse_detected{false};
    std::string track_state{"SEARCH"};
    std::vector<Blob> blobs;
    std::vector<cv::Point2f> matched_image_points;
    std::vector<cv::Point2f> matched_model_points;
};

}  // namespace polaris::detector
