#include "polaris/detector/geometric_matcher.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <opencv2/calib3d.hpp>
#include <stdexcept>

namespace polaris::detector {
namespace {
double median(std::vector<double> values) {
    const auto middle = values.begin() + static_cast<std::ptrdiff_t>(values.size() / 2);
    std::nth_element(values.begin(), middle, values.end());
    return *middle;
}

cv::Point2f robustCenter(const std::vector<cv::Point2f>& points) {
    std::vector<double> x;
    std::vector<double> y;
    x.reserve(points.size());
    y.reserve(points.size());
    for (const auto& point : points) {
        x.push_back(point.x);
        y.push_back(point.y);
    }
    return {static_cast<float>(median(std::move(x))),
            static_cast<float>(median(std::move(y)))};
}

double medianRadius(const std::vector<cv::Point2f>& points, const cv::Point2f center) {
    std::vector<double> radii;
    radii.reserve(points.size());
    for (const auto& point : points) {
        radii.push_back(cv::norm(point - center));
    }
    return median(std::move(radii));
}

cv::Point2f transformPoint(const cv::Mat& affine, const cv::Point2f point) {
    return {
        static_cast<float>(affine.at<double>(0, 0) * point.x +
                           affine.at<double>(0, 1) * point.y +
                           affine.at<double>(0, 2)),
        static_cast<float>(affine.at<double>(1, 0) * point.x +
                           affine.at<double>(1, 1) * point.y +
                           affine.at<double>(1, 2))
    };
}

struct Correspondences {
    std::vector<cv::Point2f> model;
    std::vector<cv::Point2f> image;
};

Correspondences assignNearest(const std::vector<cv::Point2f>& model,
                              const std::vector<cv::Point2f>& image,
                              const cv::Mat& affine, const double max_distance) {
    struct Pair { std::size_t model; std::size_t image; double distance; };
    std::vector<Pair> pairs;
    for (std::size_t m = 0; m < model.size(); ++m) {
        const auto predicted = transformPoint(affine, model[m]);
        for (std::size_t i = 0; i < image.size(); ++i) {
            const double distance = cv::norm(predicted - image[i]);
            if (distance <= max_distance) pairs.push_back({m, i, distance});
        }
    }
    std::ranges::sort(pairs, {}, &Pair::distance);
    std::vector<bool> used_model(model.size());
    std::vector<bool> used_image(image.size());
    Correspondences out;
    for (const auto& pair : pairs) {
        if (used_model[pair.model] || used_image[pair.image]) continue;
        used_model[pair.model] = true;
        used_image[pair.image] = true;
        out.model.push_back(model[pair.model]);
        out.image.push_back(image[pair.image]);
    }
    return out;
}
}

GeometricMatcher::GeometricMatcher(std::vector<cv::Point2f> model,
                                   const double max_distance_ratio,
                                   const std::size_t minimum_matches,
                                   const cv::Point2f beacon_center_model)
    : model_(std::move(model)),
      beacon_center_model_(beacon_center_model),
      max_distance_ratio_(max_distance_ratio),
      minimum_matches_(minimum_matches) {
    if (model_.size() < 4 || max_distance_ratio_ <= 0.0 ||
        minimum_matches_ > model_.size()) {
        throw std::invalid_argument("invalid geometric matcher configuration");
    }
}

GeometricMatch GeometricMatcher::match(
    const std::vector<cv::Point2f>& candidates) const {
    GeometricMatch best;
    if (candidates.size() < minimum_matches_) return best;
    const auto model_center = robustCenter(model_);
    const auto image_center = robustCenter(candidates);
    const double model_radius = medianRadius(model_, model_center);
    const double image_radius = medianRadius(candidates, image_center);
    if (model_radius <= 0.0 || image_radius <= 0.0) return best;
    const double scale = image_radius / model_radius;
    const double max_distance = std::max(2.0, image_radius * max_distance_ratio_);
    Correspondences best_initial_pairs;
    cv::Mat best_initial_affine;
    double best_initial_score = -std::numeric_limits<double>::infinity();

    for (const auto& model_anchor : model_) {
        const cv::Point2f model_vector = model_anchor - model_center;
        if (cv::norm(model_vector) < model_radius * 0.2) continue;
        for (const auto& image_anchor : candidates) {
            const cv::Point2f image_vector = image_anchor - image_center;
            if (cv::norm(image_vector) < image_radius * 0.2) continue;
            const double angle = std::atan2(image_vector.y, image_vector.x) -
                                 std::atan2(model_vector.y, model_vector.x);
            const double cosine = std::cos(angle) * scale;
            const double sine = std::sin(angle) * scale;
            cv::Mat initial = (cv::Mat_<double>(2, 3) <<
                cosine, -sine, image_center.x - cosine * model_center.x +
                    sine * model_center.y,
                sine, cosine, image_center.y - sine * model_center.x -
                    cosine * model_center.y);
            auto pairs = assignNearest(model_, candidates, initial, max_distance);
            if (pairs.model.size() < minimum_matches_) continue;
            double initial_error = 0.0;
            for (std::size_t i = 0; i < pairs.model.size(); ++i) {
                initial_error += cv::norm(
                    transformPoint(initial, pairs.model[i]) - pairs.image[i]);
            }
            const double score = static_cast<double>(pairs.model.size()) -
                initial_error / (max_distance * static_cast<double>(pairs.model.size()));
            if (score > best_initial_score) {
                best_initial_score = score;
                best_initial_pairs = std::move(pairs);
                best_initial_affine = initial;
            }
        }
    }
    if (best_initial_pairs.model.size() < minimum_matches_) return best;
    cv::Mat inlier_mask;
    cv::Mat refined = cv::estimateAffinePartial2D(
        best_initial_pairs.model, best_initial_pairs.image, inlier_mask, cv::RANSAC,
        std::max(1.5, max_distance * 0.5), 500, 0.995, 10);
    if (refined.empty()) refined = best_initial_affine;
    auto refined_pairs = assignNearest(model_, candidates, refined, max_distance * 0.7);
    if (refined_pairs.model.size() < minimum_matches_) return best;
    double squared_error = 0.0;
    for (std::size_t i = 0; i < refined_pairs.model.size(); ++i) {
        const double error = cv::norm(
            transformPoint(refined, refined_pairs.model[i]) - refined_pairs.image[i]);
        squared_error += error * error;
    }
    const double rms = std::sqrt(
        squared_error / static_cast<double>(refined_pairs.model.size()));
    const double coverage = static_cast<double>(refined_pairs.model.size()) /
                            static_cast<double>(model_.size());
    const double geometry = std::clamp(1.0 - rms / max_distance, 0.0, 1.0);
    best.valid = true;
    best.confidence = 0.65 * coverage + 0.35 * geometry;
    best.rms_error_px = rms;
    best.affine_model_to_image = refined;
    best.scale_px_per_model_unit = std::hypot(
        refined.at<double>(0, 0), refined.at<double>(1, 0));
    best.model_points = std::move(refined_pairs.model);
    best.image_points = std::move(refined_pairs.image);
    // A partial five-LED ring has its own slightly asymmetric sample center.
    // Steering must nevertheless target the center of the complete beacon.
    best.center_px = transformPoint(refined, beacon_center_model_);
    best.image_radius_px = medianRadius(best.image_points,
        cv::Point2f{static_cast<float>(best.center_px.x),
                    static_cast<float>(best.center_px.y)});
    return best;
}

}  // namespace polaris::detector
