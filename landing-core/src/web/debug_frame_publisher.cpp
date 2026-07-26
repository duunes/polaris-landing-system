#include "polaris/web/debug_frame_publisher.hpp"

#include <chrono>
#include <filesystem>
#include <fstream>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <spdlog/spdlog.h>
#include <vector>

namespace polaris::web {
namespace fs = std::filesystem;

DebugFramePublisher::DebugFramePublisher(common::WebDebugConfig config)
    : config_(std::move(config)) {}
DebugFramePublisher::~DebugFramePublisher() { stop(); }

void DebugFramePublisher::start() {
    if (!config_.enabled || thread_.joinable()) return;
    fs::create_directories(config_.publish_directory);
    thread_ = std::jthread([this](std::stop_token token) { run(token); });
    spdlog::info("Web debug publisher enabled: {}", config_.publish_directory.string());
}

void DebugFramePublisher::stop() {
    if (!thread_.joinable()) return;
    thread_.request_stop();
    condition_.notify_all();
    thread_.join();
}

void DebugFramePublisher::submit(
    cv::Mat overlay, const detector::BeaconDetection& detection,
    const double camera_fps, const std::uint64_t dropped_frames) {
    if (!config_.enabled) return;
    {
        std::scoped_lock lock(mutex_);
        latest_ = {std::move(overlay), detection, camera_fps, dropped_frames,
                   ++submitted_sequence_};
    }
    condition_.notify_one();
}

void DebugFramePublisher::run(const std::stop_token token) {
    const auto period = std::chrono::duration_cast<std::chrono::steady_clock::duration>(
        std::chrono::duration<double>(1.0 / config_.publish_fps));
    std::uint64_t published_sequence = 0;
    auto next_publish = std::chrono::steady_clock::now();
    while (!token.stop_requested()) {
        Pending pending;
        {
            std::unique_lock lock(mutex_);
            condition_.wait(lock, token, [&] {
                return latest_.sequence > published_sequence;
            });
            if (token.stop_requested()) break;
            pending = latest_;
        }
        const auto now = std::chrono::steady_clock::now();
        if (now < next_publish) {
            std::this_thread::sleep_until(next_publish);
            if (token.stop_requested()) break;
            std::scoped_lock lock(mutex_);
            pending = latest_;
        }
        try {
            publish(pending);
            published_sequence = pending.sequence;
        } catch (const std::exception& error) {
            spdlog::warn("Web debug frame publish failed: {}", error.what());
        }
        next_publish = std::chrono::steady_clock::now() + period;
    }
}

void DebugFramePublisher::publish(const Pending& pending) {
    cv::Mat output = pending.overlay;
    const int source_width = output.cols;
    const int source_height = output.rows;
    if (output.cols > config_.max_width) {
        const double scale = static_cast<double>(config_.max_width) /
                             static_cast<double>(output.cols);
        cv::resize(output, output, {}, scale, scale, cv::INTER_AREA);
    }
    std::vector<unsigned char> jpeg;
    if (!cv::imencode(".jpg", output, jpeg,
                      {cv::IMWRITE_JPEG_QUALITY, config_.jpeg_quality})) {
        throw std::runtime_error("OpenCV JPEG encoding failed");
    }
    const fs::path image_part = config_.publish_directory / "latest.part.jpg";
    const fs::path image_final = config_.publish_directory / "latest.jpg";
    {
        std::ofstream stream(image_part, std::ios::binary | std::ios::trunc);
        stream.write(reinterpret_cast<const char*>(jpeg.data()),
                     static_cast<std::streamsize>(jpeg.size()));
        if (!stream) throw std::runtime_error("cannot write debug JPEG");
    }
    fs::rename(image_part, image_final);

    const fs::path status_part = config_.publish_directory / "status.part.json";
    const fs::path status_final = config_.publish_directory / "status.json";
    const auto& detection = pending.detection;
    {
        std::ofstream stream(status_part, std::ios::trunc);
        stream << "{\"sequence\":" << pending.sequence
               << ",\"frame_id\":" << detection.frame_id
               << ",\"detected\":" << (detection.detected ? "true" : "false")
               << ",\"confidence\":" << detection.confidence
               << ",\"center_x_px\":" << detection.center_px.x
               << ",\"center_y_px\":" << detection.center_px.y
               << ",\"image_width_px\":" << source_width
               << ",\"image_height_px\":" << source_height
               << ",\"candidate_blobs\":" << detection.candidate_blob_count
               << ",\"matched_leds\":" << detection.matched_led_count
               << ",\"rejected_blobs\":" << detection.rejected_blob_count
               << ",\"temporal_used\":"
               << (detection.temporal_used ? "true" : "false")
               << ",\"temporal_frame_count\":" << detection.temporal_frame_count
               << ",\"visible_ring_count\":" << detection.visible_ring_count
               << ",\"track_locked\":"
               << (detection.track_locked ? "true" : "false")
               << ",\"coarse_detected\":"
               << (detection.coarse_detected ? "true" : "false")
               << ",\"track_state\":\"" << detection.track_state << "\""
               << ",\"processing_time_ms\":" << detection.processing_time_ms
               << ",\"camera_fps\":" << pending.camera_fps
               << ",\"dropped_frames\":" << pending.dropped_frames << "}\n";
        if (!stream) throw std::runtime_error("cannot write debug status");
    }
    fs::rename(status_part, status_final);
}

}  // namespace polaris::web
