#include "polaris/camera/camera_service.hpp"

#include <cmath>
#include <opencv2/imgproc.hpp>
#include <opencv2/videoio.hpp>
#include <spdlog/spdlog.h>
#include <thread>

namespace polaris::camera {

CameraService::CameraService(common::CameraConfig config)
    : config_(std::move(config)), ring_(config_.ring_buffer_frames) {}
CameraService::~CameraService() { stop(); }

bool CameraService::start() {
    if (thread_.joinable()) return true;
    thread_ = std::jthread([this](std::stop_token token) { run(token); });
    return true;
}

void CameraService::stop() {
    if (thread_.joinable()) {
        thread_.request_stop();
        thread_.join();
    }
    healthy_.store(false);
}

std::optional<Frame> CameraService::latest() const { return ring_.latest(); }
std::optional<Frame> CameraService::closestTo(
    std::chrono::steady_clock::time_point target) const { return ring_.closestTo(target); }
std::uint64_t CameraService::droppedFrames() const noexcept { return dropped_frames_.load(); }
double CameraService::measuredFps() const noexcept { return measured_fps_.load(); }
bool CameraService::healthy() const noexcept { return healthy_.load(); }

void CameraService::run(const std::stop_token token) {
    std::uint64_t frame_id = 0;
    auto fps_epoch = std::chrono::steady_clock::now();
    auto previous_capture = fps_epoch;
    std::uint64_t fps_frames = 0;
    int consecutive_failures = 0;
    cv::VideoCapture capture;

    while (!token.stop_requested()) {
        if (config_.backend == "gstreamer" && !capture.isOpened()) {
            const std::string pipeline = config_.pipeline.empty()
                ? "libcamerasrc ae-enable=" +
                    std::string(config_.auto_exposure ? "true" : "false") +
                    " exposure-time-mode=" +
                    std::string(config_.auto_exposure ? "auto" : "manual") +
                    " exposure-time=" + std::to_string(config_.exposure_us) +
                    " analogue-gain-mode=" +
                    std::string(config_.auto_exposure ? "auto" : "manual") +
                    " analogue-gain=" + std::to_string(config_.gain) +
                    " ! video/x-raw,width=" +
                    std::to_string(config_.width) + ",height=" +
                    std::to_string(config_.height) + ",framerate=" +
                    std::to_string(static_cast<int>(config_.fps)) +
                    "/1 ! videoconvert ! video/x-raw,format=GRAY8 "
                    "! appsink drop=true max-buffers=1 sync=false"
                : config_.pipeline;
            spdlog::info("Opening camera with GStreamer pipeline: {}", pipeline);
            if (!capture.open(pipeline, cv::CAP_GSTREAMER)) {
                healthy_.store(false);
                ++consecutive_failures;
                spdlog::error("Camera open failed; retrying in {} ms", config_.reopen_delay_ms);
                std::this_thread::sleep_for(
                    std::chrono::milliseconds(config_.reopen_delay_ms));
                continue;
            }
            consecutive_failures = 0;
            spdlog::info("Camera opened");
        }

        cv::Mat image;
        if (config_.backend == "synthetic") {
            image = cv::Mat::zeros(config_.height, config_.width, CV_8UC1);
            const int x = static_cast<int>((frame_id * 7U) %
                static_cast<std::uint64_t>(config_.width));
            cv::circle(image, {x, config_.height / 2}, 7, cv::Scalar{255}, -1);
            std::this_thread::sleep_for(std::chrono::duration<double>(1.0 / config_.fps));
        } else if (!capture.read(image) || image.empty()) {
            ++dropped_frames_;
            ++consecutive_failures;
            healthy_.store(false);
            spdlog::warn("Camera frame read failed ({}/{}); reopening",
                         consecutive_failures, config_.max_consecutive_failures);
            capture.release();
            continue;
        }
        if (image.channels() != 1) cv::cvtColor(image, image, cv::COLOR_BGR2GRAY);

        const auto monotonic = std::chrono::steady_clock::now();
        if (config_.backend != "synthetic" && frame_id > 0) {
            const double periods = std::chrono::duration<double>(
                monotonic - previous_capture).count() * config_.fps;
            if (periods > 1.5) {
                const auto rounded_periods = static_cast<std::uint64_t>(
                    std::llround(periods));
                if (rounded_periods > 1U) {
                    const auto missed = rounded_periods - 1U;
                    dropped_frames_.fetch_add(missed);
                    spdlog::warn("Estimated {} dropped camera frame(s)", missed);
                }
            }
        }
        previous_capture = monotonic;
        ring_.push(Frame{frame_id++, monotonic, std::chrono::system_clock::now(),
                         std::move(image)});
        healthy_.store(true);
        ++fps_frames;
        const auto elapsed = monotonic - fps_epoch;
        if (elapsed >= std::chrono::seconds(1)) {
            measured_fps_.store(static_cast<double>(fps_frames) /
                std::chrono::duration<double>(elapsed).count());
            fps_frames = 0;
            fps_epoch = monotonic;
        }
    }
    capture.release();
    healthy_.store(false);
    spdlog::info("Camera thread stopped");
}

}  // namespace polaris::camera
