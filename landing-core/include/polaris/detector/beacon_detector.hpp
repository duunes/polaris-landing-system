#pragma once

#include "polaris/camera/frame.hpp"
#include "polaris/common/config.hpp"
#include "polaris/detector/beacon_detection.hpp"
#include "polaris/detector/geometric_matcher.hpp"

#include <opencv2/core/mat.hpp>
#include <Eigen/Core>
#include <chrono>
#include <deque>
#include <vector>

namespace polaris::detector {

class BeaconDetector {
public:
    explicit BeaconDetector(common::DetectorConfig config);
    [[nodiscard]] BeaconDetection detect(const camera::Frame& frame) noexcept;
    [[nodiscard]] cv::Mat drawDebugOverlay(
        const cv::Mat& gray, const BeaconDetection& detection) const;

private:
    struct CoarseObservation {
        cv::Point2d center;
        double area{};
        double radius{};
        std::chrono::steady_clock::time_point time;
    };
    struct TemporalFrame {
        cv::Mat image;
        cv::Point2d shift_to_latest;
    };
    struct MatcherSpec {
        GeometricMatcher matcher;
        std::size_t ring_count{};
        double center_weight{1.0};
    };
    [[nodiscard]] cv::Mat threshold(const cv::Mat& gray) const;
    [[nodiscard]] std::vector<Blob> extractBlobs(
        const cv::Mat& gray, const cv::Mat& mask, std::size_t& total,
        std::size_t& rejected) const;
    void initializeKalman(const cv::Point2d& center,
                          std::chrono::steady_clock::time_point time);
    [[nodiscard]] cv::Point2d predictKalman(
        std::chrono::steady_clock::time_point time);
    void correctKalman(const cv::Point2d& center, double measurement_noise);
    void updateCoarseTrack(
        const cv::Mat& gray, std::chrono::steady_clock::time_point time);
    common::DetectorConfig config_;
    std::vector<MatcherSpec> matchers_;
    std::deque<TemporalFrame> temporal_frames_;
    cv::Mat temporal_composite_;
    cv::Mat temporal_motion_reference_;
    cv::Point2d temporal_bright_centroid_;
    bool temporal_bright_centroid_valid_{false};
    std::uint64_t temporal_sequence_{};
    bool track_locked_{false};
    cv::Point2d last_track_center_;
    double last_track_scale_{};
    std::size_t track_miss_frames_{};
    std::size_t last_matcher_index_{static_cast<std::size_t>(-1)};
    bool kalman_initialized_{false};
    Eigen::Vector4d kalman_state_{Eigen::Vector4d::Zero()};
    Eigen::Matrix4d kalman_covariance_{Eigen::Matrix4d::Identity()};
    std::chrono::steady_clock::time_point kalman_time_;
    std::deque<CoarseObservation> coarse_history_;
    bool coarse_locked_{false};
    cv::Point2d coarse_center_;
    cv::Point2d coarse_velocity_;
    std::chrono::steady_clock::time_point coarse_time_;
    std::size_t coarse_miss_frames_{};
    std::uint64_t coarse_sequence_{};
    double coarse_confidence_{};
};

}  // namespace polaris::detector
