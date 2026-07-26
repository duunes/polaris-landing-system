#include "polaris/camera/camera_service.hpp"
#include "polaris/common/config.hpp"
#include "polaris/detector/beacon_detector.hpp"
#include "polaris/web/debug_frame_publisher.hpp"

#include <atomic>
#include <chrono>
#include <csignal>
#include <filesystem>
#include <iostream>
#include <opencv2/highgui.hpp>
#include <opencv2/imgproc.hpp>
#include <spdlog/spdlog.h>
#include <thread>

namespace {
std::atomic_bool stop_requested{false};
extern "C" void signalHandler(int) { stop_requested.store(true); }
}

int main(int argc, char** argv) {
    const std::filesystem::path config_path =
        argc > 1 ? argv[1] : "config/camera.yaml";
    try {
        const auto config = polaris::common::loadConfig(config_path);
        spdlog::set_level(spdlog::level::from_str(config.log_level));
        std::signal(SIGINT, signalHandler);
        std::signal(SIGTERM, signalHandler);
        spdlog::info("Polaris Landing Core phase 2 starting; config={}",
                     config_path.string());

        polaris::camera::CameraService camera(config.camera);
        polaris::detector::BeaconDetector detector(config.detector);
        polaris::web::DebugFramePublisher web_publisher(config.web);
        camera.start();
        web_publisher.start();
        std::uint64_t last_frame_id = UINT64_MAX;
        auto next_web_overlay = std::chrono::steady_clock::now();
        const auto web_overlay_period =
            std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                std::chrono::duration<double>(
                    1.0 / config.web.publish_fps));

        while (!stop_requested.load()) {
            const auto frame = camera.latest();
            if (!frame || frame->frame_id == last_frame_id) {
                std::this_thread::sleep_for(std::chrono::milliseconds(1));
                continue;
            }
            last_frame_id = frame->frame_id;  // latest-frame-wins queue policy
            const auto detection = detector.detect(*frame);
            if (detection.detected) {
                spdlog::debug("frame={} beacon=true center=({:.1f},{:.1f}) "
                              "matched={} confidence={:.2f} latency_ms={:.2f}",
                    detection.frame_id, detection.center_px.x, detection.center_px.y,
                    detection.matched_led_count, detection.confidence,
                    detection.processing_time_ms);
            }
            const auto now = std::chrono::steady_clock::now();
            const bool web_overlay_due =
                config.web.enabled && now >= next_web_overlay;
            if (config.display || web_overlay_due) {
                const cv::Mat view = detector.drawDebugOverlay(frame->image, detection);
                if (web_overlay_due) {
                    web_publisher.submit(view, detection, camera.measuredFps(),
                                         camera.droppedFrames());
                    next_web_overlay = now + web_overlay_period;
                }
                if (config.display) {
                    cv::imshow("Polaris Phase 2", view);
                    if (cv::waitKey(1) == 27) stop_requested.store(true);
                }
            }
        }
        web_publisher.stop();
        camera.stop();
        cv::destroyAllWindows();
        spdlog::info("Polaris Landing Core stopped cleanly; drops={} fps={:.1f}",
                     camera.droppedFrames(), camera.measuredFps());
        return 0;
    } catch (const std::exception& error) {
        spdlog::critical("Startup or controlled-boundary failure: {}", error.what());
        return 1;
    }
}
