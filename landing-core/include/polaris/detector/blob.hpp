#pragma once

#include <opencv2/core/types.hpp>

namespace polaris::detector {

struct Blob {
    bool accepted{false};
    cv::Point2d center_px;
    double area{};
    double perimeter{};
    double circularity{};
    double mean_intensity{};
    double max_intensity{};
    double eccentricity{};
    cv::Rect bounding_box;
};

}  // namespace polaris::detector
