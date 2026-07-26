#include "polaris/detector/beacon_detector.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <Eigen/LU>
#include <limits>
#include <opencv2/imgproc.hpp>
#include <optional>

namespace polaris::detector {
namespace {
std::vector<std::vector<cv::Point2f>> ringSubsets(
    const std::vector<cv::Point2f>& model) {
    if (model.size() != 5 && model.size() != 10 && model.size() != 15) {
        return {};
    }
    cv::Point2f center{};
    for (const auto& point : model) center += point;
    center *= 1.0F / static_cast<float>(model.size());
    std::vector<cv::Point2f> radial = model;
    std::ranges::sort(radial, [center](const auto& left, const auto& right) {
        return cv::norm(left - center) < cv::norm(right - center);
    });
    std::vector<std::vector<cv::Point2f>> rings;
    for (std::size_t offset = 0; offset < radial.size(); offset += 5) {
        rings.emplace_back(radial.begin() +
                               static_cast<std::ptrdiff_t>(offset),
                           radial.begin() +
                               static_cast<std::ptrdiff_t>(offset + 5));
    }
    return rings;
}

std::vector<cv::Point2f> combine(const std::vector<cv::Point2f>& first,
                                 const std::vector<cv::Point2f>& second) {
    std::vector<cv::Point2f> result = first;
    result.insert(result.end(), second.begin(), second.end());
    return result;
}

cv::Point2f arithmeticCenter(const std::vector<cv::Point2f>& points) {
    cv::Point2f center{};
    for (const auto& point : points) center += point;
    return center * (1.0F / static_cast<float>(points.size()));
}
}

BeaconDetector::BeaconDetector(common::DetectorConfig config)
    : config_(std::move(config)) {
    if (config_.led_models.empty()) config_.led_models.push_back(config_.led_model);
    for (const auto& model : config_.led_models) {
        const cv::Point2f beacon_center = arithmeticCenter(model);
        const std::size_t ring_count = model.size() / 5;
        const std::size_t direct_minimum = std::max<std::size_t>(
            4, std::min(config_.min_matched_leds,
                        (model.size() * 7 + 9) / 10));
        matchers_.push_back({
            GeometricMatcher(model, config_.match_max_distance_ratio,
                             direct_minimum, beacon_center),
            ring_count, std::array{0.8, 1.25, 1.7}[ring_count - 1]
        });
        if (!config_.hierarchical_rings_enabled) continue;
        const auto rings = ringSubsets(model);
        if (rings.size() == 3) {
            matchers_.push_back({
                GeometricMatcher(combine(rings[0], rings[1]),
                                 config_.match_max_distance_ratio, 7,
                                 beacon_center), 2, 1.1});
            matchers_.push_back({
                GeometricMatcher(combine(rings[1], rings[2]),
                                 config_.match_max_distance_ratio, 7,
                                 beacon_center), 2, 1.35});
            matchers_.push_back({
                GeometricMatcher(combine(rings[0], rings[2]),
                                 config_.match_max_distance_ratio, 7,
                                 beacon_center), 2, 1.25});
        }
        if (rings.size() <= 1) continue;
        for (std::size_t ring_index = 0; ring_index < rings.size();
             ++ring_index) {
            const double relative_radius =
                0.8 + 0.45 * static_cast<double>(ring_index) /
                          static_cast<double>(rings.size() - 1);
            matchers_.push_back({
                GeometricMatcher(rings[ring_index],
                                 config_.match_max_distance_ratio, 4,
                                 beacon_center), 1,
                relative_radius});
        }
    }
}

void BeaconDetector::initializeKalman(
    const cv::Point2d& center,
    const std::chrono::steady_clock::time_point time) {
    kalman_state_ << center.x, center.y, 0.0, 0.0;
    kalman_covariance_.setZero();
    kalman_covariance_.diagonal() << 25.0, 25.0, 2500.0, 2500.0;
    kalman_time_ = time;
    kalman_initialized_ = true;
}

cv::Point2d BeaconDetector::predictKalman(
    const std::chrono::steady_clock::time_point time) {
    if (!kalman_initialized_) return {};
    const double dt = std::clamp(
        std::chrono::duration<double>(time - kalman_time_).count(),
        0.001, 0.2);
    Eigen::Matrix4d transition = Eigen::Matrix4d::Identity();
    transition(0, 2) = dt;
    transition(1, 3) = dt;
    const double q2 = config_.kalman_process_noise_px *
                      config_.kalman_process_noise_px;
    const double dt2 = dt * dt;
    const double dt3 = dt2 * dt;
    const double dt4 = dt2 * dt2;
    Eigen::Matrix4d process = Eigen::Matrix4d::Zero();
    process(0, 0) = process(1, 1) = 0.25 * dt4 * q2;
    process(0, 2) = process(2, 0) = 0.5 * dt3 * q2;
    process(1, 3) = process(3, 1) = 0.5 * dt3 * q2;
    process(2, 2) = process(3, 3) = dt2 * q2;
    kalman_state_ = transition * kalman_state_;
    kalman_covariance_ =
        transition * kalman_covariance_ * transition.transpose() + process;
    kalman_time_ = time;
    return {kalman_state_(0), kalman_state_(1)};
}

void BeaconDetector::correctKalman(
    const cv::Point2d& center, const double measurement_noise) {
    Eigen::Matrix<double, 2, 4> observation =
        Eigen::Matrix<double, 2, 4>::Zero();
    observation(0, 0) = 1.0;
    observation(1, 1) = 1.0;
    const Eigen::Matrix2d noise =
        Eigen::Matrix2d::Identity() * measurement_noise * measurement_noise;
    const Eigen::Vector2d innovation{center.x - kalman_state_(0),
                                     center.y - kalman_state_(1)};
    const Eigen::Matrix2d innovation_covariance =
        observation * kalman_covariance_ * observation.transpose() + noise;
    const Eigen::Matrix<double, 4, 2> gain =
        kalman_covariance_ * observation.transpose() *
        innovation_covariance.inverse();
    kalman_state_ += gain * innovation;
    kalman_covariance_ =
        (Eigen::Matrix4d::Identity() - gain * observation) *
        kalman_covariance_;
}

void BeaconDetector::updateCoarseTrack(
    const cv::Mat& gray,
    const std::chrono::steady_clock::time_point time) {
    if (!config_.coarse_enabled) return;
    cv::Mat analysis = gray;
    cv::Point roi_offset{};
    if (coarse_locked_) {
        const int margin = static_cast<int>(std::ceil(
            config_.coarse_max_step_px +
            config_.coarse_cluster_radius_px));
        const cv::Rect image_bounds{0, 0, gray.cols, gray.rows};
        const cv::Rect requested{
            static_cast<int>(std::lround(coarse_center_.x)) - margin,
            static_cast<int>(std::lround(coarse_center_.y)) - margin,
            2 * margin + 1, 2 * margin + 1};
        const cv::Rect roi = requested & image_bounds;
        if (!roi.empty()) {
            analysis = gray(roi);
            roi_offset = roi.tl();
        }
    }
    cv::Mat mask;
    cv::threshold(analysis, mask, config_.coarse_threshold, 255,
                  cv::THRESH_BINARY);
    cv::Mat labels;
    cv::Mat statistics;
    cv::Mat centroids;
    const int count = cv::connectedComponentsWithStats(
        mask, labels, statistics, centroids, 8, CV_32S);
    struct Component {
        cv::Point2d center;
        double area;
    };
    std::vector<Component> components;
    for (int label = 1; label < count; ++label) {
        const int area = statistics.at<int>(label, cv::CC_STAT_AREA);
        if (area < config_.coarse_min_component_area ||
            area > config_.coarse_max_component_area) {
            continue;
        }
        components.push_back({
            {centroids.at<double>(label, 0) + roi_offset.x,
             centroids.at<double>(label, 1) + roi_offset.y},
            static_cast<double>(area)});
    }

    std::optional<CoarseObservation> best;
    double best_score = -1.0;
    for (const auto& seed : components) {
        double area = 0.0;
        cv::Point2d weighted{};
        std::size_t members = 0;
        for (const auto& component : components) {
            if (cv::norm(component.center - seed.center) >
                config_.coarse_cluster_radius_px) {
                continue;
            }
            area += component.area;
            weighted += component.center * component.area;
            ++members;
        }
        if (area < static_cast<double>(config_.coarse_min_component_area)) {
            continue;
        }
        const cv::Point2d center = weighted * (1.0 / area);
        if (!coarse_locked_ &&
            (center.x < config_.coarse_acquire_border_margin_px ||
             center.y < config_.coarse_acquire_border_margin_px ||
             center.x >= gray.cols -
                 config_.coarse_acquire_border_margin_px ||
             center.y >= gray.rows -
                 config_.coarse_acquire_border_margin_px)) {
            continue;
        }
        double radius = 0.0;
        for (const auto& component : components) {
            const double distance = cv::norm(component.center - center);
            if (distance <= config_.coarse_cluster_radius_px) {
                radius = std::max(
                    radius, distance + std::sqrt(component.area / CV_PI));
            }
        }
        if (coarse_locked_ &&
            cv::norm(center - coarse_center_) >
                config_.coarse_max_step_px) {
            continue;
        }
        const double proximity_bonus = coarse_locked_
            ? std::max(0.0, config_.coarse_max_step_px -
                               cv::norm(center - coarse_center_)) : 0.0;
        const double score = area + 3.0 * static_cast<double>(members) +
                             proximity_bonus;
        if (score > best_score) {
            best = CoarseObservation{center, area, radius, time};
            best_score = score;
        }
    }

    if (!best) {
        ++coarse_miss_frames_;
        if (coarse_locked_) {
            const double dt = std::clamp(
                std::chrono::duration<double>(time - coarse_time_).count(),
                0.0, 0.2);
            coarse_center_ += coarse_velocity_ * dt;
            coarse_time_ = time;
        }
        if (coarse_miss_frames_ > config_.coarse_timeout_frames) {
            coarse_locked_ = false;
            coarse_history_.clear();
            coarse_confidence_ = 0.0;
        }
        return;
    }

    coarse_miss_frames_ = 0;
    if (!coarse_history_.empty() &&
        cv::norm(best->center - coarse_history_.back().center) >
            config_.coarse_max_step_px) {
        coarse_history_.clear();
    }
    coarse_history_.push_back(*best);
    while (coarse_history_.size() >
           config_.coarse_confirm_frames) {
        coarse_history_.pop_front();
    }
    if (coarse_time_.time_since_epoch().count() != 0) {
        const double dt = std::clamp(
            std::chrono::duration<double>(time - coarse_time_).count(),
            0.001, 0.2);
        const cv::Point2d measured_velocity =
            (best->center - coarse_center_) * (1.0 / dt);
        coarse_velocity_ =
            0.75 * coarse_velocity_ + 0.25 * measured_velocity;
        coarse_center_ = 0.35 * coarse_center_ + 0.65 * best->center;
    } else {
        coarse_center_ = best->center;
    }
    coarse_time_ = time;

    if (coarse_history_.size() >= config_.coarse_confirm_frames) {
        double minimum_area = std::numeric_limits<double>::max();
        double maximum_area = 0.0;
        double minimum_radius = std::numeric_limits<double>::max();
        double maximum_radius = 0.0;
        for (const auto& observation : coarse_history_) {
            minimum_area = std::min(minimum_area, observation.area);
            maximum_area = std::max(maximum_area, observation.area);
            minimum_radius = std::min(minimum_radius, observation.radius);
            maximum_radius = std::max(maximum_radius, observation.radius);
        }
        const double area_variation = maximum_area > 0.0
            ? (maximum_area - minimum_area) / maximum_area : 0.0;
        const double radius_variation = maximum_radius > 0.0
            ? (maximum_radius - minimum_radius) / maximum_radius : 0.0;
        const double variation = std::max(area_variation, radius_variation);
        std::vector<double> feature;
        feature.reserve(coarse_history_.size());
        for (const auto& observation : coarse_history_) {
            feature.push_back(
                std::log1p(observation.area) +
                0.7 * std::log1p(observation.radius));
        }
        const auto meanLagDifference =
            [&](const std::size_t lag) {
                double difference = 0.0;
                std::size_t comparisons = 0;
                for (std::size_t index = lag; index < feature.size(); ++index) {
                    difference += std::abs(
                        feature[index] - feature[index - lag]);
                    ++comparisons;
                }
                return comparisons > 0
                    ? difference / static_cast<double>(comparisons)
                    : std::numeric_limits<double>::max();
            };
        double cycle_error = std::numeric_limits<double>::max();
        const std::size_t cycle_begin =
            config_.coarse_cycle_frames > 2
                ? config_.coarse_cycle_frames - 2 : 1;
        for (std::size_t lag = cycle_begin;
             lag <= config_.coarse_cycle_frames + 2 &&
             lag < feature.size(); ++lag) {
            cycle_error = std::min(cycle_error, meanLagDifference(lag));
        }
        double phase_delta = 0.0;
        const std::size_t phase_begin =
            config_.coarse_phase_frames > 1
                ? config_.coarse_phase_frames - 1 : 1;
        for (std::size_t lag = phase_begin;
             lag <= config_.coarse_phase_frames + 1 &&
             lag < feature.size(); ++lag) {
            phase_delta = std::max(phase_delta, meanLagDifference(lag));
        }
        const bool temporal_signature =
            phase_delta >= config_.coarse_min_phase_delta &&
            cycle_error <= phase_delta *
                config_.coarse_max_cycle_error_ratio;
        bool phase_plateaus = false;
        for (std::size_t offset = 0;
             offset < config_.coarse_phase_frames; ++offset) {
            std::array<double, 3> sums{};
            std::array<std::size_t, 3> counts{};
            for (std::size_t index = 0; index < feature.size(); ++index) {
                const std::size_t phase =
                    ((index + offset) / config_.coarse_phase_frames) % 3;
                sums[phase] += feature[index];
                ++counts[phase];
            }
            if (std::ranges::any_of(counts, [](const auto phase_count) {
                    return phase_count < 2;
                })) {
                continue;
            }
            std::array<double, 3> means{};
            for (std::size_t phase = 0; phase < 3; ++phase) {
                means[phase] =
                    sums[phase] / static_cast<double>(counts[phase]);
            }
            double squared_scatter = 0.0;
            for (std::size_t index = 0; index < feature.size(); ++index) {
                const std::size_t phase =
                    ((index + offset) / config_.coarse_phase_frames) % 3;
                const double residual = feature[index] - means[phase];
                squared_scatter += residual * residual;
            }
            const double scatter = std::sqrt(
                squared_scatter / static_cast<double>(feature.size()));
            const auto [minimum_mean, maximum_mean] =
                std::ranges::minmax(means);
            const double separation = maximum_mean - minimum_mean;
            if (separation >= config_.coarse_min_phase_separation &&
                scatter <= separation *
                    config_.coarse_max_phase_scatter_ratio) {
                phase_plateaus = true;
                break;
            }
        }
        if (variation >= config_.coarse_min_size_variation &&
            temporal_signature && phase_plateaus) {
            coarse_locked_ = true;
            coarse_confidence_ = std::clamp(
                0.55 + 0.25 * variation +
                0.20 * (1.0 - cycle_error / phase_delta),
                0.0, 0.95);
        }
    }
}

cv::Mat BeaconDetector::threshold(const cv::Mat& gray) const {
    cv::Mat mask;
    if (config_.threshold_mode == "otsu") {
        cv::threshold(gray, mask, 0, 255, cv::THRESH_BINARY | cv::THRESH_OTSU);
    } else if (config_.threshold_mode == "adaptive") {
        cv::adaptiveThreshold(gray, mask, 255, cv::ADAPTIVE_THRESH_GAUSSIAN_C,
                              cv::THRESH_BINARY, config_.adaptive_block_size,
                              config_.adaptive_c);
    } else {
        cv::threshold(gray, mask, config_.threshold, 255, cv::THRESH_BINARY);
    }
    if (config_.morphology_open_size > 1) {
        const auto kernel = cv::getStructuringElement(
            cv::MORPH_ELLIPSE, {config_.morphology_open_size,
                                config_.morphology_open_size});
        cv::morphologyEx(mask, mask, cv::MORPH_OPEN, kernel);
    }
    if (config_.morphology_close_size > 1) {
        const auto kernel = cv::getStructuringElement(
            cv::MORPH_ELLIPSE, {config_.morphology_close_size,
                                config_.morphology_close_size});
        cv::morphologyEx(mask, mask, cv::MORPH_CLOSE, kernel);
    }
    return mask;
}

std::vector<Blob> BeaconDetector::extractBlobs(
    const cv::Mat& gray, const cv::Mat& mask, std::size_t& total,
    std::size_t& rejected) const {
    std::vector<std::vector<cv::Point>> contours;
    cv::findContours(mask, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
    total = contours.size();
    std::vector<Blob> blobs;
    blobs.reserve(std::min<std::size_t>(contours.size(), 160));
    for (const auto& contour : contours) {
        Blob blob;
        blob.area = cv::contourArea(contour);
        blob.bounding_box = cv::boundingRect(contour);
        // Most clutter contours are sub-pixel speckles or large connected
        // background regions. Reject them before arc length, moments,
        // eccentricity, masks, and intensity statistics.
        if (blob.area < config_.min_blob_area ||
            blob.area > config_.max_blob_area) {
            ++rejected;
            if (blobs.size() < 120) blobs.push_back(blob);
            continue;
        }
        blob.perimeter = cv::arcLength(contour, true);
        blob.circularity = blob.perimeter > 0.0
            ? 4.0 * CV_PI * blob.area / (blob.perimeter * blob.perimeter) : 0.0;
        const auto moments = cv::moments(contour);
        if (moments.m00 <= 0.0) {
            ++rejected;
            continue;
        }
        blob.center_px = {moments.m10 / moments.m00, moments.m01 / moments.m00};
        const double xx = moments.mu20 / moments.m00;
        const double yy = moments.mu02 / moments.m00;
        const double xy = moments.mu11 / moments.m00;
        const double trace = xx + yy;
        const double discriminant = std::sqrt(
            std::max(0.0, (xx - yy) * (xx - yy) + 4.0 * xy * xy));
        const double major = 0.5 * (trace + discriminant);
        const double minor = 0.5 * (trace - discriminant);
        blob.eccentricity = major > 0.0
            ? std::sqrt(std::clamp(1.0 - minor / major, 0.0, 1.0)) : 1.0;

        const bool geometry_accepted =
            blob.area >= config_.min_blob_area &&
            blob.area <= config_.max_blob_area &&
            blob.circularity >= config_.min_circularity &&
            blob.eccentricity <= config_.max_eccentricity;
        if (!geometry_accepted) {
            ++rejected;
            if (blobs.size() < 120) blobs.push_back(blob);
            continue;
        }
        cv::Mat contour_mask = cv::Mat::zeros(blob.bounding_box.size(), CV_8UC1);
        std::vector<cv::Point> shifted;
        shifted.reserve(contour.size());
        for (const auto& point : contour) shifted.push_back(point - blob.bounding_box.tl());
        std::vector<std::vector<cv::Point>> one{std::move(shifted)};
        cv::drawContours(contour_mask, one, 0, cv::Scalar{255}, cv::FILLED);
        const cv::Mat gray_roi = gray(blob.bounding_box);
        double maximum = 0.0;
        cv::minMaxLoc(gray_roi, nullptr, &maximum, nullptr, nullptr, contour_mask);
        blob.mean_intensity = cv::mean(gray_roi, contour_mask)[0];
        blob.max_intensity = maximum;

        blob.accepted = blob.mean_intensity >= config_.min_intensity;
        if (!blob.accepted) ++rejected;
        if (blob.accepted || blobs.size() < 120) blobs.push_back(blob);
    }
    return blobs;
}

BeaconDetection BeaconDetector::detect(const camera::Frame& frame) noexcept {
    const auto started = std::chrono::steady_clock::now();
    BeaconDetection out;
    out.frame_id = frame.frame_id;
    out.capture_time_ns = static_cast<std::uint64_t>(
        std::chrono::duration_cast<std::chrono::nanoseconds>(
            frame.system_time.time_since_epoch()).count());
    try {
        if (frame.image.empty() || frame.image.type() != CV_8UC1) return out;
        updateCoarseTrack(frame.image, frame.monotonic_time);
        ++coarse_sequence_;
        if (coarse_locked_ &&
            coarse_sequence_ % config_.coarse_geometry_stride != 0) {
            out.coarse_detected = true;
            out.track_state = "COARSE";
            out.center_px = coarse_center_;
            out.confidence = coarse_confidence_;
            out.processing_time_ms =
                std::chrono::duration<double, std::milli>(
                    std::chrono::steady_clock::now() - started).count();
            return out;
        }
        cv::Mat detection_image = frame.image;
        bool temporal_composite_updated = false;
        if (config_.temporal_enabled && !track_locked_ && !coarse_locked_) {
            cv::Point2d frame_shift{};
            bool motion_valid = true;
            cv::Mat motion_current;
            if (config_.temporal_motion_compensation) {
                const cv::Mat bright_mask = threshold(frame.image);
                const cv::Moments bright_moments =
                    cv::moments(bright_mask, true);
                const bool bright_centroid_valid =
                    bright_moments.m00 >= 2.0;
                const cv::Point2d bright_centroid = bright_centroid_valid
                    ? cv::Point2d{bright_moments.m10 / bright_moments.m00,
                                  bright_moments.m01 / bright_moments.m00}
                    : cv::Point2d{};
                cv::resize(frame.image, motion_current, {}, 
                           config_.temporal_motion_scale,
                           config_.temporal_motion_scale, cv::INTER_AREA);
                motion_current.convertTo(motion_current, CV_32F);
                if (!temporal_motion_reference_.empty()) {
                    double response = 0.0;
                    const cv::Point2d scaled_shift = cv::phaseCorrelate(
                        temporal_motion_reference_, motion_current, cv::noArray(),
                        &response);
                    if (response >= config_.temporal_motion_min_response) {
                        frame_shift =
                            scaled_shift / config_.temporal_motion_scale;
                    } else if (bright_centroid_valid &&
                               temporal_bright_centroid_valid_) {
                        frame_shift =
                            bright_centroid - temporal_bright_centroid_;
                    }
                    motion_valid = std::isfinite(frame_shift.x) &&
                                   std::isfinite(frame_shift.y);
                    if (cv::norm(frame_shift) >
                        config_.temporal_motion_max_step_px) {
                        // A ring phase change, a bright distractor, or an
                        // ambiguous correlation can jump abruptly. Ignore
                        // that estimate without throwing away a valid cycle.
                        // At 30 FPS, a real >50 px single-frame displacement
                        // is outside the precision-tracking envelope anyway.
                        frame_shift = {};
                    }
                }
                temporal_bright_centroid_ = bright_centroid;
                temporal_bright_centroid_valid_ = bright_centroid_valid;
            }
            if (!motion_valid) {
                temporal_frames_.clear();
                temporal_composite_.release();
            } else {
                for (auto& old : temporal_frames_) {
                    old.shift_to_latest += frame_shift;
                }
            }
            // Camera backends may recycle their image storage. Keep an owned
            // snapshot so the temporal history cannot silently become 18
            // references to the newest frame.
            temporal_frames_.push_back({frame.image.clone(), {}});
            temporal_motion_reference_ = motion_current;
            ++temporal_sequence_;
            while (temporal_frames_.size() > config_.temporal_window_frames) {
                temporal_frames_.pop_front();
            }
            out.temporal_frame_count = temporal_frames_.size();
            if (temporal_frames_.size() >= config_.temporal_min_frames) {
                if (temporal_composite_.empty() ||
                    temporal_sequence_ % config_.temporal_update_stride == 0) {
                    temporal_composite_updated = true;
                    temporal_composite_ = cv::Mat::zeros(
                        frame.image.size(), frame.image.type());
                    const auto accumulate_frame =
                        [&](const TemporalFrame& temporal) {
                        if (!config_.temporal_motion_compensation ||
                            cv::norm(temporal.shift_to_latest) < 0.05) {
                            cv::max(temporal_composite_, temporal.image,
                                    temporal_composite_);
                            return;
                        }
                        cv::Mat aligned;
                        const cv::Matx23d translation{
                            1.0, 0.0, temporal.shift_to_latest.x,
                            0.0, 1.0, temporal.shift_to_latest.y};
                        cv::warpAffine(
                            temporal.image, aligned, translation,
                            frame.image.size(), cv::INTER_NEAREST,
                            cv::BORDER_CONSTANT, cv::Scalar{0});
                        cv::max(temporal_composite_, aligned,
                                temporal_composite_);
                    };
                    // One frame per known 200 ms phase is sufficient. Warping
                    // all 24 full-resolution frames adds CPU load and motion
                    // smear without adding geometric information.
                    for (std::size_t index = 0;
                         index < temporal_frames_.size();
                         index += config_.temporal_update_stride) {
                        accumulate_frame(temporal_frames_[index]);
                    }
                    const std::size_t last = temporal_frames_.size() - 1;
                    if (last % config_.temporal_update_stride != 0) {
                        accumulate_frame(temporal_frames_.back());
                    }
                }
                detection_image = temporal_composite_;
                out.temporal_used = true;
                // Between temporal updates this image is byte-for-byte the
                // same composite as on the previous call. Re-running contour
                // extraction and every template matcher would only consume
                // CPU and increase camera latency. Coarse blink tracking above
                // still observes every incoming frame.
                if (!temporal_composite_updated) {
                    out.track_state = "SEARCH";
                    out.processing_time_ms =
                        std::chrono::duration<double, std::milli>(
                            std::chrono::steady_clock::now() - started).count();
                    return out;
                }
            }
        } else if (track_locked_ || coarse_locked_) {
            // Once acquired, the current five-LED ring plus Kalman prediction
            // is the real-time control measurement. The expensive multi-frame
            // composite is only an acquisition path.
            temporal_frames_.clear();
            temporal_composite_.release();
            temporal_motion_reference_.release();
            temporal_bright_centroid_valid_ = false;
        }
        const cv::Mat mask = threshold(detection_image);
        std::size_t total = 0;
        std::size_t rejected = 0;
        out.blobs = extractBlobs(detection_image, mask, total, rejected);
        out.candidate_blob_count = total;
        std::vector<Blob> accepted;
        for (const auto& blob : out.blobs) {
            if (blob.accepted) accepted.push_back(blob);
        }
        if (config_.near_high_threshold_enabled &&
            config_.threshold_mode == "fixed" &&
            config_.near_high_threshold > config_.threshold) {
            cv::Mat near_mask;
            cv::threshold(detection_image, near_mask,
                          config_.near_high_threshold, 255, cv::THRESH_BINARY);
            std::size_t near_total = 0;
            std::size_t near_rejected = 0;
            auto near_blobs = extractBlobs(
                detection_image, near_mask, near_total, near_rejected);
            total += near_total;
            rejected += near_rejected;
            for (auto& blob : near_blobs) {
                if (blob.accepted) {
                    const bool duplicate = std::ranges::any_of(
                        accepted, [&](const Blob& existing) {
                            return cv::norm(existing.center_px -
                                            blob.center_px) < 4.0;
                        });
                    if (!duplicate) accepted.push_back(blob);
                }
                out.blobs.push_back(std::move(blob));
            }
            out.candidate_blob_count = total;
        }
        if (track_locked_) {
            const double tracking_roi_radius =
                1.5 * config_.track_max_center_jump_px;
            std::erase_if(accepted, [&](const Blob& blob) {
                return cv::norm(blob.center_px - last_track_center_) >
                       tracking_roi_radius;
            });
        }
        if (accepted.size() > config_.max_candidate_blobs) {
            const auto blob_score = [](const Blob& blob) {
                return blob.mean_intensity * blob.circularity;
            };
            const auto brighter = [&](const Blob& left, const Blob& right) {
                return blob_score(left) > blob_score(right);
            };
            // Coarse-to-fine load shedding: first rank 120 px spatial tiles by
            // how many LED-like blobs they contain, then spend the candidate
            // budget inside the densest tiles. Sparse exterior tiles are only
            // sampled after the likely beacon region has been preserved.
            constexpr int tile_size = 120;
            const int tile_columns =
                (frame.image.cols + tile_size - 1) / tile_size;
            const int tile_rows =
                (frame.image.rows + tile_size - 1) / tile_size;
            std::vector<std::vector<Blob>> tiles(
                static_cast<std::size_t>(tile_columns * tile_rows));
            for (const auto& blob : accepted) {
                const int column = std::clamp(
                    static_cast<int>(blob.center_px.x) / tile_size,
                    0, tile_columns - 1);
                const int row = std::clamp(
                    static_cast<int>(blob.center_px.y) / tile_size,
                    0, tile_rows - 1);
                tiles[static_cast<std::size_t>(
                    row * tile_columns + column)].push_back(blob);
            }
            for (auto& tile : tiles) std::ranges::sort(tile, brighter);
            std::ranges::sort(tiles, [&](const auto& left, const auto& right) {
                if (left.size() != right.size()) {
                    return left.size() > right.size();
                }
                return !left.empty() && !right.empty() &&
                       blob_score(left.front()) > blob_score(right.front());
            });
            std::vector<Blob> prioritized;
            prioritized.reserve(config_.max_candidate_blobs);
            for (const auto& tile : tiles) {
                for (const auto& blob : tile) {
                    if (prioritized.size() >=
                        config_.max_candidate_blobs) break;
                    prioritized.push_back(blob);
                }
                if (prioritized.size() >=
                    config_.max_candidate_blobs) break;
            }
            rejected += accepted.size() - config_.max_candidate_blobs;
            accepted = std::move(prioritized);
        }
        out.rejected_blob_count = rejected;

        std::vector<cv::Point2f> centers;
        centers.reserve(accepted.size());
        for (const auto& blob : accepted) {
            centers.emplace_back(static_cast<float>(blob.center_px.x),
                                 static_cast<float>(blob.center_px.y));
        }
        std::vector<cv::Point2f> current_frame_centers;
        if (out.temporal_used && config_.near_single_ring_acquire &&
            !config_.near_single_ring_requires_temporal_signature) {
            const cv::Mat current_mask = threshold(frame.image);
            std::size_t current_total = 0;
            std::size_t current_rejected = 0;
            const auto current_blobs = extractBlobs(
                frame.image, current_mask, current_total, current_rejected);
            std::vector<Blob> current_accepted;
            for (const auto& blob : current_blobs) {
                if (blob.accepted) current_accepted.push_back(blob);
            }
            if (current_accepted.size() > config_.max_candidate_blobs) {
                std::ranges::sort(
                    current_accepted,
                    [](const Blob& left, const Blob& right) {
                        return left.mean_intensity * left.circularity >
                               right.mean_intensity * right.circularity;
                    });
                current_accepted.resize(config_.max_candidate_blobs);
            }
            current_frame_centers.reserve(current_accepted.size());
            for (const auto& blob : current_accepted) {
                current_frame_centers.emplace_back(
                    static_cast<float>(blob.center_px.x),
                    static_cast<float>(blob.center_px.y));
            }
        }
        if (config_.use_subpixel && !centers.empty()) {
            cv::cornerSubPix(detection_image, centers,
                {config_.subpixel_window, config_.subpixel_window}, {-1, -1},
                {cv::TermCriteria::EPS | cv::TermCriteria::MAX_ITER, 20, 0.01});
        }
        // During temporal SEARCH, a cold single-ring acquisition is forbidden
        // until the coarse 600 ms signature is confirmed. Once confirmed the
        // detector leaves the composite path and the main centers above
        // already come from the current raw frame. A second full extraction
        // here was therefore redundant.
        GeometricMatch best_observed;
        GeometricMatch match;
        std::size_t matched_rings = 0;
        std::size_t matched_matcher_index =
            static_cast<std::size_t>(-1);
        double matched_center_weight = 1.0;
        double best_score = -1.0;
        const bool was_locked = track_locked_;
        const cv::Point2d predicted_center =
            config_.kalman_enabled && kalman_initialized_
                ? predictKalman(frame.monotonic_time)
                : last_track_center_;
        const auto evaluate = [&](const GeometricMatch& candidate,
                                  const std::size_t ring_count,
                                  const bool current_frame_ring,
                                  const double center_weight,
                                  const std::size_t matcher_index) {
            if (candidate.valid &&
                (!best_observed.valid ||
                 candidate.confidence > best_observed.confidence)) {
                best_observed = candidate;
            }
            if (!candidate.valid) return false;
            const bool cluttered =
                out.candidate_blob_count >=
                    config_.clutter_candidate_threshold;
            const bool signature_near_candidate =
                coarse_locked_ &&
                cv::norm(candidate.center_px - coarse_center_) <=
                    config_.coarse_cluster_radius_px;
            const bool temporal_ring_candidate =
                !was_locked && ring_count == 1 && out.temporal_used &&
                candidate.image_points.size() >= 4 &&
                candidate.confidence >= config_.near_single_ring_min_confidence;
            if (!was_locked && ring_count < 3 &&
                config_.near_single_ring_requires_temporal_signature &&
                !signature_near_candidate && !temporal_ring_candidate) {
                return false;
            }
            if (!was_locked && ring_count == 3 &&
                candidate.confidence <
                    config_.clutter_full_min_confidence) {
                return false;
            }
            if (!was_locked && cluttered) {
                if (ring_count == 3 &&
                    candidate.confidence <
                        config_.clutter_full_min_confidence) {
                    return false;
                }
            }
            const bool near_acquire =
                !was_locked &&
                (current_frame_ring || temporal_ring_candidate) &&
                config_.near_single_ring_acquire && ring_count == 1 &&
                (!config_.near_single_ring_requires_temporal_signature ||
                 signature_near_candidate || temporal_ring_candidate) &&
                candidate.image_radius_px >=
                    config_.near_single_ring_min_radius_px &&
                candidate.confidence >=
                    config_.near_single_ring_min_confidence;
            if (!was_locked &&
                ring_count < config_.acquire_min_rings && !near_acquire) {
                return false;
            }
            if (was_locked) {
                const double center_jump =
                    cv::norm(candidate.center_px - predicted_center);
                const double scale_ratio = last_track_scale_ > 0.0
                    ? candidate.scale_px_per_model_unit / last_track_scale_ : 1.0;
                if (center_jump > config_.track_max_center_jump_px ||
                    scale_ratio < config_.track_min_scale_ratio ||
                    scale_ratio > config_.track_max_scale_ratio) {
                    return false;
                }
                if (config_.kalman_enabled && kalman_initialized_) {
                    const double measurement_noise =
                        config_.kalman_measurement_noise_px /
                        (center_weight *
                         std::max(0.25, candidate.confidence));
                    const Eigen::Vector2d residual{
                        candidate.center_px.x - predicted_center.x,
                        candidate.center_px.y - predicted_center.y};
                    const Eigen::Matrix2d innovation_covariance =
                        kalman_covariance_.topLeftCorner<2, 2>() +
                        Eigen::Matrix2d::Identity() *
                            measurement_noise * measurement_noise;
                    const double mahalanobis_squared =
                        residual.dot(innovation_covariance.inverse() * residual);
                    if (mahalanobis_squared >
                        config_.kalman_gate_sigma *
                        config_.kalman_gate_sigma) {
                        return false;
                    }
                }
            }
            const double required_confidence = near_acquire
                ? config_.near_single_ring_min_confidence
                : (was_locked ? config_.track_min_confidence
                              : config_.min_confidence);
            if (candidate.confidence < required_confidence) return false;
            const double score = candidate.confidence +
                                 0.03 * static_cast<double>(ring_count);
            if (!match.valid || score > best_score) {
                match = candidate;
                matched_rings = ring_count;
                matched_center_weight = center_weight;
                matched_matcher_index = matcher_index;
                best_score = score;
            }
            return was_locked && ring_count == 3;
        };
        bool reused_matcher = false;
        if (was_locked && last_matcher_index_ < matchers_.size()) {
            const auto& spec = matchers_[last_matcher_index_];
            evaluate(spec.matcher.match(centers), spec.ring_count,
                     !out.temporal_used && spec.ring_count == 1,
                     spec.center_weight, last_matcher_index_);
            reused_matcher = match.valid;
        }
        if (!reused_matcher) {
            for (std::size_t index = 0; index < matchers_.size(); ++index) {
                if (was_locked && index == last_matcher_index_) continue;
                const auto& spec = matchers_[index];
                const bool use_current_frame =
                    spec.ring_count == 1 &&
                    !current_frame_centers.empty();
                const auto candidate = spec.matcher.match(
                    use_current_frame ? current_frame_centers : centers);
                const bool current_frame_ring =
                    spec.ring_count == 1 &&
                    (!out.temporal_used || use_current_frame);
                if (evaluate(candidate, spec.ring_count, current_frame_ring,
                             spec.center_weight, index)) break;
            }
        }
        if (match.valid) {
            coarse_locked_ = false;
            coarse_history_.clear();
            coarse_confidence_ = 0.0;
            if (config_.kalman_enabled) {
                if (!kalman_initialized_) {
                    initializeKalman(match.center_px, frame.monotonic_time);
                } else {
                    const double measurement_noise =
                        config_.kalman_measurement_noise_px /
                        (matched_center_weight *
                         std::max(0.25, match.confidence));
                    correctKalman(match.center_px, measurement_noise);
                }
                match.center_px = {kalman_state_(0), kalman_state_(1)};
            }
            track_locked_ = true;
            track_miss_frames_ = 0;
            last_track_center_ = match.center_px;
            last_track_scale_ = match.scale_px_per_model_unit;
            last_matcher_index_ = matched_matcher_index;
            out.detected = true;
            out.track_state = matched_rings == 1 ? "PARTIAL" : "TRACK";
        } else {
            ++track_miss_frames_;
            match = best_observed;
            if (track_locked_ &&
                track_miss_frames_ <= config_.track_timeout_frames) {
                out.track_state = "COAST";
                // A rejected high-confidence observation is diagnostic, not
                // a valid track. Do not draw its points together with the
                // predicted COAST center.
                match = {};
                if (config_.kalman_enabled && kalman_initialized_) {
                    match.center_px = predicted_center;
                }
            } else {
                track_locked_ = false;
                last_track_scale_ = 0.0;
                last_matcher_index_ = static_cast<std::size_t>(-1);
                kalman_initialized_ = false;
                out.track_state = "SEARCH";
            }
        }
        if (!out.detected && !track_locked_ && coarse_locked_) {
            match = {};
            match.center_px = coarse_center_;
            match.confidence = coarse_confidence_;
            out.coarse_detected = true;
            out.track_state = "COARSE";
        }
        out.confidence = match.confidence;
        out.track_locked = track_locked_;
        out.visible_ring_count = matched_rings;
        out.center_px = match.center_px;
        out.reprojection_error_px = match.rms_error_px;
        out.matched_led_count = match.image_points.size();
        out.matched_image_points = match.image_points;
        out.matched_model_points = match.model_points;
    } catch (...) {
        out.detected = false;
        out.confidence = 0.0;
    }
    out.processing_time_ms = std::chrono::duration<double, std::milli>(
        std::chrono::steady_clock::now() - started).count();
    return out;
}

cv::Mat BeaconDetector::drawDebugOverlay(
    const cv::Mat& gray, const BeaconDetection& detection) const {
    cv::Mat display_gray;
    cv::Mat lookup(1, 256, CV_8UC1);
    for (int value = 0; value < 256; ++value) {
        lookup.at<unsigned char>(value) = static_cast<unsigned char>(std::clamp(
            255.0 * std::pow(static_cast<double>(value) / 255.0,
                             config_.debug_display_gamma),
            0.0, 255.0));
    }
    cv::LUT(gray, lookup, display_gray);
    cv::Mat overlay;
    cv::cvtColor(display_gray, overlay, cv::COLOR_GRAY2BGR);
    for (const auto& blob : detection.blobs) {
        const cv::Scalar color = blob.accepted
            ? cv::Scalar{0, 180, 255} : cv::Scalar{0, 0, 180};
        cv::rectangle(overlay, blob.bounding_box, color, blob.accepted ? 2 : 1);
        cv::circle(overlay, blob.center_px, blob.accepted ? 3 : 1,
                   color, cv::FILLED);
    }
    for (const auto& point : detection.matched_image_points) {
        cv::circle(overlay, point, 6, {0, 255, 0}, 1);
    }
    if (detection.detected) {
        cv::drawMarker(overlay, detection.center_px, {255, 0, 255},
                       cv::MARKER_CROSS, 24, 2);
    } else if (detection.coarse_detected) {
        cv::drawMarker(overlay, detection.center_px, {0, 200, 255},
                       cv::MARKER_DIAMOND, 28, 2);
        cv::circle(overlay, detection.center_px, 32, {0, 200, 255}, 2);
    }
    cv::putText(overlay,
        cv::format("id=%llu blobs=%zu match=%zu conf=%.2f %.2fms",
            static_cast<unsigned long long>(detection.frame_id),
            detection.candidate_blob_count, detection.matched_led_count,
            detection.confidence, detection.processing_time_ms),
        {12, 28}, cv::FONT_HERSHEY_SIMPLEX, 0.65,
        detection.detected ? cv::Scalar{0, 255, 0}
                           : (detection.coarse_detected
                                  ? cv::Scalar{0, 200, 255}
                                  : cv::Scalar{0, 0, 255}), 2);
    cv::putText(overlay,
        cv::format("TEMP=%s %zu/%zu", detection.temporal_used ? "ON" : "WARMUP",
                   detection.temporal_frame_count, config_.temporal_window_frames),
        {12, 51}, cv::FONT_HERSHEY_SIMPLEX, 0.55,
        detection.temporal_used ? cv::Scalar{0, 255, 0} : cv::Scalar{0, 200, 255}, 1);
    cv::putText(overlay,
        cv::format("STATE=%s rings=%zu lock=%s", detection.track_state.c_str(),
                   detection.visible_ring_count,
                   detection.track_locked ? "YES" : "NO"),
        {12, 73}, cv::FONT_HERSHEY_SIMPLEX, 0.55,
        detection.track_locked ? cv::Scalar{0, 255, 0} : cv::Scalar{0, 200, 255}, 1);
    cv::putText(overlay, "DISPLAY GAMMA ENHANCED / DETECTION RAW",
                {12, overlay.rows - 14}, cv::FONT_HERSHEY_SIMPLEX, 0.48,
                {255, 255, 255}, 1);
    return overlay;
}

}  // namespace polaris::detector
