#include "polaris/detector/beacon_detector.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <Eigen/LU>
#include <opencv2/imgproc.hpp>

namespace polaris::detector {
namespace {
std::vector<std::vector<cv::Point2f>> ringSubsets(
    const std::vector<cv::Point2f>& model) {
    if (model.size() != 15) return {};
    cv::Point2f center{};
    for (const auto& point : model) center += point;
    center *= 1.0F / static_cast<float>(model.size());
    std::vector<cv::Point2f> radial = model;
    std::ranges::sort(radial, [center](const auto& left, const auto& right) {
        return cv::norm(left - center) < cv::norm(right - center);
    });
    return {
        {radial.begin(), radial.begin() + 5},
        {radial.begin() + 5, radial.begin() + 10},
        {radial.begin() + 10, radial.end()}
    };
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
        matchers_.push_back({
            GeometricMatcher(model, config_.match_max_distance_ratio,
                             config_.min_matched_leds, beacon_center),
            3, 1.7
        });
        if (!config_.hierarchical_rings_enabled) continue;
        const auto rings = ringSubsets(model);
        if (rings.size() != 3) continue;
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
        for (std::size_t ring_index = 0; ring_index < rings.size();
             ++ring_index) {
            matchers_.push_back({
                GeometricMatcher(rings[ring_index],
                                 config_.match_max_distance_ratio, 4,
                                 beacon_center), 1,
                std::array{0.8, 1.0, 1.25}[ring_index]});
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
        blob.perimeter = cv::arcLength(contour, true);
        blob.circularity = blob.perimeter > 0.0
            ? 4.0 * CV_PI * blob.area / (blob.perimeter * blob.perimeter) : 0.0;
        blob.bounding_box = cv::boundingRect(contour);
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
        cv::Mat detection_image = frame.image;
        if (config_.temporal_enabled && !track_locked_) {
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
                    temporal_composite_ = cv::Mat::zeros(
                        frame.image.size(), frame.image.type());
                    for (const auto& temporal : temporal_frames_) {
                        if (!config_.temporal_motion_compensation ||
                            cv::norm(temporal.shift_to_latest) < 0.05) {
                            cv::max(temporal_composite_, temporal.image,
                                    temporal_composite_);
                            continue;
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
                    }
                }
                detection_image = temporal_composite_;
                out.temporal_used = true;
            }
        } else if (track_locked_) {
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
        if (accepted.size() > config_.max_candidate_blobs) {
            std::ranges::sort(accepted, [](const Blob& left, const Blob& right) {
                const double left_score = left.mean_intensity * left.circularity;
                const double right_score = right.mean_intensity * right.circularity;
                return left_score > right_score;
            });
            rejected += accepted.size() - config_.max_candidate_blobs;
            accepted.resize(config_.max_candidate_blobs);
        }
        out.rejected_blob_count = rejected;

        std::vector<cv::Point2f> centers;
        centers.reserve(accepted.size());
        for (const auto& blob : accepted) {
            centers.emplace_back(static_cast<float>(blob.center_px.x),
                                 static_cast<float>(blob.center_px.y));
        }
        if (config_.use_subpixel && !centers.empty()) {
            cv::cornerSubPix(detection_image, centers,
                {config_.subpixel_window, config_.subpixel_window}, {-1, -1},
                {cv::TermCriteria::EPS | cv::TermCriteria::MAX_ITER, 20, 0.01});
        }
        std::vector<cv::Point2f> current_centers;
        if (out.temporal_used) {
            std::size_t current_total = 0;
            std::size_t current_rejected = 0;
            const cv::Mat current_mask = threshold(frame.image);
            auto current_blobs = extractBlobs(
                frame.image, current_mask, current_total, current_rejected);
            for (const auto& blob : current_blobs) {
                if (blob.accepted) {
                    current_centers.emplace_back(
                        static_cast<float>(blob.center_px.x),
                        static_cast<float>(blob.center_px.y));
                }
            }
            if (current_centers.size() > config_.max_candidate_blobs) {
                current_centers.resize(config_.max_candidate_blobs);
            }
            if (config_.use_subpixel && !current_centers.empty()) {
                cv::cornerSubPix(frame.image, current_centers,
                    {config_.subpixel_window, config_.subpixel_window}, {-1, -1},
                    {cv::TermCriteria::EPS | cv::TermCriteria::MAX_ITER, 20, 0.01});
            }
        }
        GeometricMatch best_observed;
        GeometricMatch match;
        std::size_t matched_rings = 0;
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
                                  const double center_weight) {
            if (candidate.valid &&
                (!best_observed.valid ||
                 candidate.confidence > best_observed.confidence)) {
                best_observed = candidate;
            }
            if (!candidate.valid) return false;
            const bool near_acquire =
                !was_locked && current_frame_ring &&
                config_.near_single_ring_acquire && ring_count == 1 &&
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
                best_score = score;
            }
            return was_locked && ring_count == 3;
        };
        for (const auto& spec : matchers_) {
            const auto candidate = spec.matcher.match(centers);
            const bool current_frame_ring =
                !out.temporal_used && spec.ring_count == 1;
            if (evaluate(candidate, spec.ring_count, current_frame_ring,
                         spec.center_weight)) break;
        }
        if (!match.valid && current_centers.size() >= 4) {
            for (const auto& spec : matchers_) {
                if (spec.ring_count != 1) continue;
                evaluate(spec.matcher.match(current_centers), 1, true,
                         spec.center_weight);
            }
        }
        if (match.valid) {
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
            out.detected = true;
            out.track_state = matched_rings == 1 ? "PARTIAL" : "TRACK";
        } else {
            ++track_miss_frames_;
            match = best_observed;
            if (track_locked_ &&
                track_miss_frames_ <= config_.track_timeout_frames) {
                out.track_state = "COAST";
                if (config_.kalman_enabled && kalman_initialized_) {
                    match.center_px = predicted_center;
                }
            } else {
                track_locked_ = false;
                last_track_scale_ = 0.0;
                kalman_initialized_ = false;
                out.track_state = "SEARCH";
            }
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
    }
    cv::putText(overlay,
        cv::format("id=%llu blobs=%zu match=%zu conf=%.2f %.2fms",
            static_cast<unsigned long long>(detection.frame_id),
            detection.candidate_blob_count, detection.matched_led_count,
            detection.confidence, detection.processing_time_ms),
        {12, 28}, cv::FONT_HERSHEY_SIMPLEX, 0.65,
        detection.detected ? cv::Scalar{0, 255, 0} : cv::Scalar{0, 0, 255}, 2);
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
