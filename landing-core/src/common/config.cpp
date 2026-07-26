#include "polaris/common/config.hpp"

#include <yaml-cpp/yaml.h>
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace polaris::common {
namespace {
template <typename T>
T valueOr(const YAML::Node& node, const char* key, T fallback) {
    return node[key] ? node[key].as<T>() : fallback;
}

std::vector<cv::Point2f> defaultLedModel() {
    std::vector<cv::Point2f> points{{0.0F, 0.0F}};
    const auto ring = [&points](const int count, const float radius,
                                const float offset) {
        for (int i = 0; i < count; ++i) {
            const float angle = offset + 2.0F * static_cast<float>(CV_PI) *
                static_cast<float>(i) / static_cast<float>(count);
            points.emplace_back(radius * std::cos(angle), radius * std::sin(angle));
        }
    };
    ring(4, 0.035F, 0.13F);
    ring(5, 0.070F, 0.47F);
    ring(5, 0.105F, 0.91F);
    return points;
}
}

AppConfig loadConfig(const std::filesystem::path& path) {
    const YAML::Node root = YAML::LoadFile(path.string());
    if (!root["camera"]) {
        throw std::runtime_error("configuration requires a 'camera' section");
    }
    AppConfig out;
    const auto camera = root["camera"];
    out.camera.backend = valueOr(camera, "backend", out.camera.backend);
    out.camera.pipeline = valueOr(camera, "pipeline", std::string{});
    out.camera.width = valueOr(camera, "width", out.camera.width);
    out.camera.height = valueOr(camera, "height", out.camera.height);
    out.camera.fps = valueOr(camera, "fps", out.camera.fps);
    out.camera.pixel_format = valueOr(camera, "pixel_format", out.camera.pixel_format);
    out.camera.exposure_us = valueOr(camera, "exposure_us", out.camera.exposure_us);
    out.camera.gain = valueOr(camera, "gain", out.camera.gain);
    out.camera.auto_exposure = valueOr(camera, "auto_exposure", out.camera.auto_exposure);
    out.camera.ring_buffer_frames =
        valueOr(camera, "ring_buffer_frames", out.camera.ring_buffer_frames);
    out.camera.reopen_delay_ms =
        valueOr(camera, "reopen_delay_ms", out.camera.reopen_delay_ms);
    out.camera.max_consecutive_failures =
        valueOr(camera, "max_consecutive_failures", out.camera.max_consecutive_failures);

    if (const auto detector = root["detector"]) {
        out.detector.mode = valueOr(detector, "mode", out.detector.mode);
        out.detector.threshold_mode =
            valueOr(detector, "threshold_mode", out.detector.threshold_mode);
        out.detector.threshold = valueOr(detector, "threshold", out.detector.threshold);
        out.detector.near_high_threshold_enabled = valueOr(
            detector, "near_high_threshold_enabled",
            out.detector.near_high_threshold_enabled);
        out.detector.near_high_threshold = valueOr(
            detector, "near_high_threshold",
            out.detector.near_high_threshold);
        out.detector.adaptive_block_size =
            valueOr(detector, "adaptive_block_size", out.detector.adaptive_block_size);
        out.detector.adaptive_c =
            valueOr(detector, "adaptive_c", out.detector.adaptive_c);
        out.detector.morphology_open_size =
            valueOr(detector, "morphology_open_size", out.detector.morphology_open_size);
        out.detector.morphology_close_size =
            valueOr(detector, "morphology_close_size", out.detector.morphology_close_size);
        out.detector.min_blob_area =
            valueOr(detector, "min_blob_area", out.detector.min_blob_area);
        out.detector.max_blob_area =
            valueOr(detector, "max_blob_area", out.detector.max_blob_area);
        out.detector.min_circularity =
            valueOr(detector, "min_circularity", out.detector.min_circularity);
        out.detector.min_intensity =
            valueOr(detector, "min_intensity", out.detector.min_intensity);
        out.detector.max_eccentricity =
            valueOr(detector, "max_eccentricity", out.detector.max_eccentricity);
        out.detector.use_subpixel =
            valueOr(detector, "use_subpixel", out.detector.use_subpixel);
        out.detector.subpixel_window =
            valueOr(detector, "subpixel_window", out.detector.subpixel_window);
        out.detector.max_candidate_blobs =
            valueOr(detector, "max_candidate_blobs", out.detector.max_candidate_blobs);
        out.detector.max_templates_per_led_count = valueOr(
            detector, "max_templates_per_led_count",
            out.detector.max_templates_per_led_count);
        out.detector.clutter_candidate_threshold = valueOr(
            detector, "clutter_candidate_threshold",
            out.detector.clutter_candidate_threshold);
        out.detector.clutter_full_min_confidence = valueOr(
            detector, "clutter_full_min_confidence",
            out.detector.clutter_full_min_confidence);
        out.detector.match_max_distance_ratio = valueOr(
            detector, "match_max_distance_ratio", out.detector.match_max_distance_ratio);
        out.detector.min_matched_leds =
            valueOr(detector, "min_matched_leds", out.detector.min_matched_leds);
        out.detector.min_confidence =
            valueOr(detector, "min_confidence", out.detector.min_confidence);
        out.detector.debug_display_gamma = valueOr(
            detector, "debug_display_gamma", out.detector.debug_display_gamma);
        out.detector.temporal_enabled =
            valueOr(detector, "temporal_enabled", out.detector.temporal_enabled);
        out.detector.temporal_window_frames = valueOr(
            detector, "temporal_window_frames", out.detector.temporal_window_frames);
        out.detector.temporal_min_frames = valueOr(
            detector, "temporal_min_frames", out.detector.temporal_min_frames);
        out.detector.temporal_update_stride = valueOr(
            detector, "temporal_update_stride", out.detector.temporal_update_stride);
        out.detector.temporal_motion_compensation = valueOr(
            detector, "temporal_motion_compensation",
            out.detector.temporal_motion_compensation);
        out.detector.temporal_motion_scale = valueOr(
            detector, "temporal_motion_scale",
            out.detector.temporal_motion_scale);
        out.detector.temporal_motion_min_response = valueOr(
            detector, "temporal_motion_min_response",
            out.detector.temporal_motion_min_response);
        out.detector.temporal_motion_max_step_px = valueOr(
            detector, "temporal_motion_max_step_px",
            out.detector.temporal_motion_max_step_px);
        out.detector.hierarchical_rings_enabled = valueOr(
            detector, "hierarchical_rings_enabled",
            out.detector.hierarchical_rings_enabled);
        out.detector.acquire_min_rings = valueOr(
            detector, "acquire_min_rings", out.detector.acquire_min_rings);
        out.detector.track_timeout_frames = valueOr(
            detector, "track_timeout_frames", out.detector.track_timeout_frames);
        out.detector.track_min_confidence = valueOr(
            detector, "track_min_confidence", out.detector.track_min_confidence);
        out.detector.track_max_center_jump_px = valueOr(
            detector, "track_max_center_jump_px",
            out.detector.track_max_center_jump_px);
        out.detector.track_min_scale_ratio = valueOr(
            detector, "track_min_scale_ratio", out.detector.track_min_scale_ratio);
        out.detector.track_max_scale_ratio = valueOr(
            detector, "track_max_scale_ratio", out.detector.track_max_scale_ratio);
        out.detector.kalman_enabled = valueOr(
            detector, "kalman_enabled", out.detector.kalman_enabled);
        out.detector.kalman_process_noise_px = valueOr(
            detector, "kalman_process_noise_px",
            out.detector.kalman_process_noise_px);
        out.detector.kalman_measurement_noise_px = valueOr(
            detector, "kalman_measurement_noise_px",
            out.detector.kalman_measurement_noise_px);
        out.detector.kalman_gate_sigma = valueOr(
            detector, "kalman_gate_sigma", out.detector.kalman_gate_sigma);
        out.detector.near_single_ring_acquire = valueOr(
            detector, "near_single_ring_acquire",
            out.detector.near_single_ring_acquire);
        out.detector.near_single_ring_requires_temporal_signature = valueOr(
            detector, "near_single_ring_requires_temporal_signature",
            out.detector.near_single_ring_requires_temporal_signature);
        out.detector.near_single_ring_min_radius_px = valueOr(
            detector, "near_single_ring_min_radius_px",
            out.detector.near_single_ring_min_radius_px);
        out.detector.near_single_ring_min_confidence = valueOr(
            detector, "near_single_ring_min_confidence",
            out.detector.near_single_ring_min_confidence);
        out.detector.coarse_enabled = valueOr(
            detector, "coarse_enabled", out.detector.coarse_enabled);
        out.detector.coarse_threshold = valueOr(
            detector, "coarse_threshold", out.detector.coarse_threshold);
        out.detector.coarse_min_component_area = valueOr(
            detector, "coarse_min_component_area",
            out.detector.coarse_min_component_area);
        out.detector.coarse_max_component_area = valueOr(
            detector, "coarse_max_component_area",
            out.detector.coarse_max_component_area);
        out.detector.coarse_cluster_radius_px = valueOr(
            detector, "coarse_cluster_radius_px",
            out.detector.coarse_cluster_radius_px);
        out.detector.coarse_confirm_frames = valueOr(
            detector, "coarse_confirm_frames",
            out.detector.coarse_confirm_frames);
        out.detector.coarse_timeout_frames = valueOr(
            detector, "coarse_timeout_frames",
            out.detector.coarse_timeout_frames);
        out.detector.coarse_geometry_stride = valueOr(
            detector, "coarse_geometry_stride",
            out.detector.coarse_geometry_stride);
        out.detector.coarse_max_step_px = valueOr(
            detector, "coarse_max_step_px",
            out.detector.coarse_max_step_px);
        out.detector.coarse_min_size_variation = valueOr(
            detector, "coarse_min_size_variation",
            out.detector.coarse_min_size_variation);
        out.detector.coarse_phase_frames = valueOr(
            detector, "coarse_phase_frames",
            out.detector.coarse_phase_frames);
        out.detector.coarse_cycle_frames = valueOr(
            detector, "coarse_cycle_frames",
            out.detector.coarse_cycle_frames);
        out.detector.coarse_min_phase_delta = valueOr(
            detector, "coarse_min_phase_delta",
            out.detector.coarse_min_phase_delta);
        out.detector.coarse_max_cycle_error_ratio = valueOr(
            detector, "coarse_max_cycle_error_ratio",
            out.detector.coarse_max_cycle_error_ratio);
        out.detector.coarse_acquire_border_margin_px = valueOr(
            detector, "coarse_acquire_border_margin_px",
            out.detector.coarse_acquire_border_margin_px);
        out.detector.coarse_min_phase_separation = valueOr(
            detector, "coarse_min_phase_separation",
            out.detector.coarse_min_phase_separation);
        out.detector.coarse_max_phase_scatter_ratio = valueOr(
            detector, "coarse_max_phase_scatter_ratio",
            out.detector.coarse_max_phase_scatter_ratio);
        out.detector.led_model_file =
            valueOr(detector, "led_model_file", std::string{});
        YAML::Node model = detector["led_model_xy_m"];
        if (!out.detector.led_model_file.empty() &&
            std::filesystem::exists(out.detector.led_model_file)) {
            const YAML::Node learned = YAML::LoadFile(
                out.detector.led_model_file.string());
            model = learned["led_model_xy_m"];
            if (const auto learned_models = learned["led_models_xy_normalized"]) {
                for (const auto& learned_model : learned_models) {
                    std::vector<cv::Point2f> points;
                    for (const auto& point : learned_model) {
                        if (!point.IsSequence() || point.size() != 2) {
                            throw std::runtime_error(
                                "each learned template point must be [x, y]");
                        }
                        points.emplace_back(
                            point[0].as<float>(), point[1].as<float>());
                    }
                    if (points.size() != 5 && points.size() != 10 &&
                        points.size() != 15) {
                        throw std::runtime_error(
                            "each learned template must contain 5, 10, or 15 points");
                    }
                    out.detector.led_models.push_back(std::move(points));
                }
            }
        }
        if (model) {
            for (const auto& point : model) {
                if (!point.IsSequence() || point.size() != 2) {
                    throw std::runtime_error("each led_model_xy_m entry must be [x, y]");
                }
                out.detector.led_model.emplace_back(
                    point[0].as<float>(), point[1].as<float>());
            }
        }
    }
    if (out.detector.led_model.empty()) out.detector.led_model = defaultLedModel();
    if (out.detector.led_models.empty()) {
        out.detector.led_models.push_back(out.detector.led_model);
    }
    if (const auto app = root["application"]) {
        out.display = valueOr(app, "display", out.display);
        out.log_level = valueOr(app, "log_level", out.log_level);
    }
    if (const auto web = root["web"]) {
        out.web.enabled = valueOr(web, "enabled", out.web.enabled);
        out.web.publish_directory = valueOr(
            web, "publish_directory", out.web.publish_directory.string());
        out.web.publish_fps = valueOr(web, "publish_fps", out.web.publish_fps);
        out.web.jpeg_quality = valueOr(web, "jpeg_quality", out.web.jpeg_quality);
        out.web.max_width = valueOr(web, "max_width", out.web.max_width);
    }
    if (out.camera.width <= 0 || out.camera.height <= 0 || out.camera.fps <= 0.0 ||
        out.camera.ring_buffer_frames == 0 || out.camera.reopen_delay_ms < 0 ||
        out.camera.max_consecutive_failures <= 0) {
        throw std::runtime_error("invalid camera dimensions, fps, buffer, or reconnect values");
    }
    if (out.detector.threshold < 0 || out.detector.threshold > 255 ||
        out.detector.near_high_threshold < 0 ||
        out.detector.near_high_threshold > 255 ||
        out.detector.min_blob_area <= 0.0 ||
        out.detector.max_blob_area < out.detector.min_blob_area ||
        out.detector.min_circularity < 0.0 || out.detector.min_circularity > 1.0 ||
        out.detector.max_eccentricity < 0.0 || out.detector.max_eccentricity > 1.0 ||
        out.detector.min_confidence < 0.0 || out.detector.min_confidence > 1.0 ||
        out.detector.debug_display_gamma <= 0.0 ||
        out.detector.debug_display_gamma > 2.0 ||
        out.detector.temporal_window_frames < 2 ||
        out.detector.temporal_min_frames < 2 ||
        out.detector.temporal_min_frames > out.detector.temporal_window_frames ||
        out.detector.temporal_update_stride == 0 ||
        out.detector.temporal_motion_scale <= 0.0 ||
        out.detector.temporal_motion_scale > 1.0 ||
        out.detector.temporal_motion_min_response < 0.0 ||
        out.detector.temporal_motion_min_response > 1.0 ||
        out.detector.temporal_motion_max_step_px <= 0.0 ||
        out.detector.acquire_min_rings < 2 ||
        out.detector.acquire_min_rings > 3 ||
        out.detector.track_timeout_frames == 0 ||
        out.detector.track_min_confidence < 0.0 ||
        out.detector.track_min_confidence > 1.0 ||
        out.detector.track_max_center_jump_px <= 0.0 ||
        out.detector.track_min_scale_ratio <= 0.0 ||
        out.detector.track_max_scale_ratio <=
            out.detector.track_min_scale_ratio ||
        out.detector.kalman_process_noise_px <= 0.0 ||
        out.detector.kalman_measurement_noise_px <= 0.0 ||
        out.detector.kalman_gate_sigma <= 0.0 ||
        out.detector.near_single_ring_min_radius_px <= 0.0 ||
        out.detector.near_single_ring_min_confidence < 0.0 ||
        out.detector.near_single_ring_min_confidence > 1.0 ||
        out.detector.coarse_threshold < 0 ||
        out.detector.coarse_threshold > 255 ||
        out.detector.coarse_min_component_area <= 0 ||
        out.detector.coarse_max_component_area <
            out.detector.coarse_min_component_area ||
        out.detector.coarse_cluster_radius_px <= 0.0 ||
        out.detector.coarse_confirm_frames < 3 ||
        out.detector.coarse_timeout_frames == 0 ||
        out.detector.coarse_geometry_stride == 0 ||
        out.detector.coarse_max_step_px <= 0.0 ||
        out.detector.coarse_min_size_variation < 0.0 ||
        out.detector.coarse_phase_frames == 0 ||
        out.detector.coarse_cycle_frames <=
            out.detector.coarse_phase_frames ||
        out.detector.coarse_confirm_frames <=
            out.detector.coarse_cycle_frames ||
        out.detector.coarse_min_phase_delta <= 0.0 ||
        out.detector.coarse_max_cycle_error_ratio <= 0.0 ||
        out.detector.coarse_max_cycle_error_ratio >= 1.0 ||
        out.detector.coarse_acquire_border_margin_px < 0 ||
        out.detector.coarse_min_phase_separation <= 0.0 ||
        out.detector.coarse_max_phase_scatter_ratio <= 0.0 ||
        out.detector.coarse_max_phase_scatter_ratio >= 1.0 ||
        out.detector.max_candidate_blobs < out.detector.min_matched_leds ||
        out.detector.max_templates_per_led_count == 0 ||
        out.detector.clutter_candidate_threshold == 0 ||
        out.detector.clutter_full_min_confidence < 0.0 ||
        out.detector.clutter_full_min_confidence > 1.0 ||
        out.detector.min_matched_leds < 4 ||
        out.detector.min_matched_leds >
            std::ranges::max(out.detector.led_models, {},
                             [](const auto& model) { return model.size(); }).size()) {
        throw std::runtime_error("invalid detector threshold, blob, confidence, or model values");
    }
    if (out.detector.threshold_mode != "fixed" &&
        out.detector.threshold_mode != "otsu" &&
        out.detector.threshold_mode != "adaptive") {
        throw std::runtime_error("detector.threshold_mode must be fixed, otsu, or adaptive");
    }
    if (std::ranges::any_of(out.detector.led_models, [](const auto& model) {
            return model.size() != 5 && model.size() != 10 &&
                   model.size() != 15;
        })) {
        throw std::runtime_error(
            "detector templates must contain 5, 10, or 15 points");
    }
    {
        std::vector<std::vector<cv::Point2f>> limited;
        for (const std::size_t point_count : {5U, 10U, 15U}) {
            std::vector<std::vector<cv::Point2f>> group;
            for (const auto& model : out.detector.led_models) {
                if (model.size() == point_count) group.push_back(model);
            }
            const std::size_t begin = group.size() >
                    out.detector.max_templates_per_led_count
                ? group.size() - out.detector.max_templates_per_led_count : 0;
            limited.insert(limited.end(), group.begin() +
                static_cast<std::ptrdiff_t>(begin), group.end());
        }
        out.detector.led_models = std::move(limited);
    }
    if (out.detector.adaptive_block_size < 3 ||
        out.detector.adaptive_block_size % 2 == 0) {
        throw std::runtime_error("detector.adaptive_block_size must be odd and >= 3");
    }
    if (out.web.publish_fps <= 0.0 || out.web.publish_fps > 30.0 ||
        out.web.jpeg_quality < 20 || out.web.jpeg_quality > 100 ||
        out.web.max_width < 160 || out.web.publish_directory.empty()) {
        throw std::runtime_error("invalid web publish fps, JPEG quality, width, or path");
    }
    if (out.camera.backend != "gstreamer" && out.camera.backend != "synthetic") {
        throw std::runtime_error("camera.backend must be 'gstreamer' or 'synthetic'");
    }
    return out;
}

}  // namespace polaris::common
