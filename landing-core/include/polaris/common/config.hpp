#pragma once

#include <cstddef>
#include <filesystem>
#include <opencv2/core/types.hpp>
#include <string>
#include <vector>

namespace polaris::common {

struct CameraConfig {
    std::string backend{"gstreamer"};
    std::string pipeline;
    int width{1280};
    int height{800};
    double fps{60.0};
    std::string pixel_format{"Y8"};
    int exposure_us{1000};
    double gain{4.0};
    bool auto_exposure{false};
    std::size_t ring_buffer_frames{120};
    int reopen_delay_ms{1000};
    int max_consecutive_failures{10};
};

struct DetectorConfig {
    std::string mode{"beacon"};
    std::string threshold_mode{"fixed"};
    int threshold{180};
    bool near_high_threshold_enabled{true};
    int near_high_threshold{180};
    int adaptive_block_size{31};
    double adaptive_c{5.0};
    int morphology_open_size{1};
    int morphology_close_size{3};
    double min_blob_area{5.0};
    double max_blob_area{500.0};
    double min_circularity{0.65};
    double min_intensity{180.0};
    double max_eccentricity{0.85};
    bool use_subpixel{true};
    int subpixel_window{5};
    std::size_t max_candidate_blobs{40};
    std::size_t max_templates_per_led_count{6};
    std::size_t clutter_candidate_threshold{40};
    double clutter_full_min_confidence{0.85};
    double match_max_distance_ratio{0.18};
    std::size_t min_matched_leds{10};
    double min_confidence{0.75};
    double debug_display_gamma{0.35};
    bool temporal_enabled{false};
    std::size_t temporal_window_frames{24};
    std::size_t temporal_min_frames{18};
    std::size_t temporal_update_stride{6};
    bool temporal_motion_compensation{true};
    double temporal_motion_scale{0.25};
    double temporal_motion_min_response{0.05};
    double temporal_motion_max_step_px{50.0};
    bool hierarchical_rings_enabled{true};
    std::size_t acquire_min_rings{2};
    std::size_t track_timeout_frames{30};
    double track_min_confidence{0.60};
    double track_max_center_jump_px{120.0};
    double track_min_scale_ratio{0.5};
    double track_max_scale_ratio{2.0};
    bool kalman_enabled{true};
    double kalman_process_noise_px{35.0};
    double kalman_measurement_noise_px{5.0};
    double kalman_gate_sigma{4.0};
    bool near_single_ring_acquire{true};
    bool near_single_ring_requires_temporal_signature{true};
    double near_single_ring_min_radius_px{25.0};
    double near_single_ring_min_confidence{0.85};
    bool coarse_enabled{true};
    int coarse_threshold{180};
    int coarse_min_component_area{2};
    int coarse_max_component_area{2000};
    double coarse_cluster_radius_px{50.0};
    std::size_t coarse_confirm_frames{30};
    std::size_t coarse_timeout_frames{8};
    std::size_t coarse_geometry_stride{6};
    double coarse_max_step_px{90.0};
    double coarse_min_size_variation{0.08};
    std::size_t coarse_phase_frames{6};
    std::size_t coarse_cycle_frames{18};
    double coarse_min_phase_delta{0.08};
    double coarse_max_cycle_error_ratio{0.65};
    int coarse_acquire_border_margin_px{60};
    double coarse_min_phase_separation{0.10};
    double coarse_max_phase_scatter_ratio{0.40};
    std::filesystem::path led_model_file;
    std::vector<cv::Point2f> led_model;
    std::vector<std::vector<cv::Point2f>> led_models;
};

struct WebDebugConfig {
    bool enabled{false};
    std::filesystem::path publish_directory{"/tmp/polaris-web"};
    double publish_fps{10.0};
    int jpeg_quality{80};
    int max_width{960};
};

struct AppConfig {
    CameraConfig camera;
    DetectorConfig detector;
    WebDebugConfig web;
    bool display{false};
    std::string log_level{"info"};
};

[[nodiscard]] AppConfig loadConfig(const std::filesystem::path& path);

}  // namespace polaris::common
