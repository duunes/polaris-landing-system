#pragma once

#include <cstddef>
#include <opencv2/core/mat.hpp>
#include <opencv2/core/types.hpp>
#include <vector>

namespace polaris::detector {

struct GeometricMatch {
    bool valid{false};
    double confidence{};
    double rms_error_px{};
    double scale_px_per_model_unit{};
    double image_radius_px{};
    cv::Point2d center_px;
    cv::Mat affine_model_to_image;
    std::vector<cv::Point2f> image_points;
    std::vector<cv::Point2f> model_points;
};

class GeometricMatcher {
public:
    GeometricMatcher(std::vector<cv::Point2f> model, double max_distance_ratio,
                     std::size_t minimum_matches,
                     cv::Point2f beacon_center_model);
    [[nodiscard]] GeometricMatch match(
        const std::vector<cv::Point2f>& candidates) const;

private:
    std::vector<cv::Point2f> model_;
    cv::Point2f beacon_center_model_;
    double max_distance_ratio_;
    std::size_t minimum_matches_;
};

}  // namespace polaris::detector
