#include "polaris/camera/frame.hpp"
#include "polaris/detector/beacon_detector.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <iostream>
#include <opencv2/imgproc.hpp>
#include <stdexcept>
#include <vector>

namespace {
void require(const bool condition, const char* message) {
    if (!condition) throw std::runtime_error(message);
}

std::vector<cv::Point2f> model() {
    std::vector<cv::Point2f> points{{0.0F, 0.0F}};
    const auto addRing = [&points](const int count, const float radius,
                                   const float offset) {
        for (int i = 0; i < count; ++i) {
            const float angle = offset + 2.0F * static_cast<float>(CV_PI) *
                static_cast<float>(i) / static_cast<float>(count);
            points.emplace_back(radius * std::cos(angle), radius * std::sin(angle));
        }
    };
    addRing(4, 0.035F, 0.13F);
    addRing(5, 0.070F, 0.47F);
    addRing(5, 0.105F, 0.91F);
    return points;
}

polaris::common::DetectorConfig config() {
    polaris::common::DetectorConfig value;
    value.threshold = 180;
    value.min_blob_area = 20.0;
    value.max_blob_area = 150.0;
    value.min_circularity = 0.65;
    value.min_intensity = 200.0;
    value.max_eccentricity = 0.75;
    value.morphology_close_size = 1;
    value.use_subpixel = true;
    value.led_model = model();
    value.min_matched_leds = 12;
    value.min_confidence = 0.75;
    value.match_max_distance_ratio = 0.20;
    return value;
}
}

int main() {
    const auto detector_config = config();
    polaris::detector::BeaconDetector detector(detector_config);
    cv::Mat image = cv::Mat::zeros(600, 800, CV_8UC1);
    const double angle = 0.37;
    const double scale = 1450.0;
    for (const auto& point : detector_config.led_model) {
        const cv::Point2d transformed{
            410.0 + scale * (std::cos(angle) * point.x - std::sin(angle) * point.y),
            285.0 + scale * (std::sin(angle) * point.x + std::cos(angle) * point.y)};
        cv::circle(image, transformed, 5, cv::Scalar{245}, cv::FILLED, cv::LINE_AA);
    }
    cv::circle(image, {80, 70}, 5, cv::Scalar{255}, cv::FILLED);
    cv::circle(image, {720, 510}, 4, cv::Scalar{255}, cv::FILLED);
    polaris::camera::Frame frame{42, std::chrono::steady_clock::now(),
                                 std::chrono::system_clock::now(), image};
    const auto detection = detector.detect(frame);
    require(detection.detected, "synthetic beacon was not detected");
    require(detection.matched_led_count >= 12, "too few LEDs matched");
    require(detection.visible_ring_count >= 2, "full beacon did not acquire ring track");
    require(detection.track_locked, "full beacon did not lock tracker");
    require(cv::norm(detection.center_px - cv::Point2d{410.0, 285.0}) < 5.0,
            "beacon center is inaccurate");
    require(detection.rejected_blob_count == 0, "valid round blobs were rejected");

    cv::Mat partial = cv::Mat::zeros(600, 800, CV_8UC1);
    for (std::size_t index = 0; index < 5; ++index) {
        const auto point = detector_config.led_model[index];
        const cv::Point2d transformed{
            410.0 + scale * (std::cos(angle) * point.x - std::sin(angle) * point.y),
            285.0 + scale * (std::sin(angle) * point.x + std::cos(angle) * point.y)};
        cv::circle(partial, transformed, 5, cv::Scalar{245}, cv::FILLED, cv::LINE_AA);
    }
    frame.image = partial;
    const auto partial_detection = detector.detect(frame);
    require(partial_detection.detected, "tracked single ring was not accepted");
    require(partial_detection.visible_ring_count == 1,
            "partial tracking did not select one ring");
    require(partial_detection.track_state == "PARTIAL",
            "partial tracking state mismatch");
    require(cv::norm(partial_detection.center_px -
                     cv::Point2d{410.0, 285.0}) < 5.0,
            "single ring did not preserve the complete beacon center");

    polaris::detector::BeaconDetector near_detector(detector_config);
    frame.image = partial;
    const auto near_acquisition = near_detector.detect(frame);
    require(near_acquisition.detected,
            "large clean single ring did not acquire in near mode");
    require(near_acquisition.visible_ring_count == 1,
            "near acquisition did not select a single ring");

    cv::Mat negative = cv::Mat::zeros(600, 800, CV_8UC1);
    cv::circle(negative, {100, 100}, 5, cv::Scalar{255}, cv::FILLED);
    frame.image = negative;
    const auto absent = detector.detect(frame);
    require(!absent.detected, "single blob must not match a beacon");
    require(absent.track_state == "COAST",
            "missing ring did not enter Kalman coast state");
    require(cv::norm(absent.center_px - cv::Point2d{410.0, 285.0}) < 6.0,
            "Kalman coast did not preserve the plausible target center");

    auto moving_config = detector_config;
    moving_config.temporal_enabled = true;
    moving_config.temporal_window_frames = 18;
    moving_config.temporal_min_frames = 18;
    moving_config.temporal_update_stride = 1;
    moving_config.temporal_motion_compensation = true;
    moving_config.temporal_motion_scale = 0.5;
    moving_config.temporal_motion_min_response = 0.02;
    moving_config.temporal_motion_max_step_px = 10.0;
    moving_config.near_single_ring_acquire = false;
    polaris::detector::BeaconDetector moving_detector(moving_config);

    cv::Mat background(600, 800, CV_8UC1);
    cv::RNG random{12345};
    random.fill(background, cv::RNG::UNIFORM, 0, 70);
    std::vector<cv::Point2f> radial = moving_config.led_model;
    std::ranges::sort(radial, [](const auto& left, const auto& right) {
        return cv::norm(left) < cv::norm(right);
    });
    polaris::detector::BeaconDetection moving_detection;
    for (int index = 0; index < 18; ++index) {
        cv::Mat phase = background.clone();
        const int active_ring = index / 6;
        for (int led = active_ring * 5; led < (active_ring + 1) * 5; ++led) {
            const auto& point = radial[led];
            cv::circle(phase,
                {static_cast<int>(410.0 + scale * point.x),
                 static_cast<int>(285.0 + scale * point.y)},
                5, cv::Scalar{245}, cv::FILLED, cv::LINE_AA);
        }
        const cv::Matx23d motion{1.0, 0.0, 2.0 * index,
                                0.0, 1.0, 1.0 * index};
        cv::warpAffine(phase, frame.image, motion, phase.size(),
                       cv::INTER_NEAREST, cv::BORDER_CONSTANT, cv::Scalar{0});
        frame.frame_id = static_cast<std::uint64_t>(100 + index);
        moving_detection = moving_detector.detect(frame);
    }
    std::cout << "moving detected=" << moving_detection.detected
              << " temporal=" << moving_detection.temporal_used
              << " frames=" << moving_detection.temporal_frame_count
              << " blobs=" << moving_detection.candidate_blob_count
              << " matched=" << moving_detection.matched_led_count
              << " conf=" << moving_detection.confidence << '\n';
    require(moving_detection.detected,
            "motion-compensated blinking beacon was not detected");
    require(moving_detection.visible_ring_count >= 2,
            "moving blinking beacon did not combine its rings");
    std::cout << "beacon_detector_test passed\n";
}
