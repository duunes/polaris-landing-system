#include "polaris/camera/frame.hpp"
#include "polaris/common/config.hpp"
#include "polaris/detector/beacon_detector.hpp"

#include <algorithm>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <opencv2/imgcodecs.hpp>
#include <string>
#include <vector>

namespace fs = std::filesystem;

namespace {
struct Arguments {
    fs::path input;
    fs::path config;
    fs::path output;
};

Arguments parseArguments(const int argc, char** argv) {
    Arguments out;
    for (int i = 1; i + 1 < argc; i += 2) {
        const std::string option = argv[i];
        if (option == "--input") out.input = argv[i + 1];
        else if (option == "--config") out.config = argv[i + 1];
        else if (option == "--output") out.output = argv[i + 1];
        else throw std::runtime_error("unknown option: " + option);
    }
    if (out.input.empty() || out.config.empty() || out.output.empty()) {
        throw std::runtime_error(
            "usage: polaris-offline --input DIR --config FILE --output DIR");
    }
    return out;
}

std::vector<fs::path> findImages(const fs::path& root) {
    std::vector<fs::path> images;
    for (const auto& entry : fs::recursive_directory_iterator(root)) {
        if (!entry.is_regular_file()) continue;
        std::string extension = entry.path().extension().string();
        std::ranges::transform(extension, extension.begin(), ::tolower);
        if (extension == ".jpg" || extension == ".jpeg" ||
            extension == ".png" || extension == ".pgm") {
            images.push_back(entry.path());
        }
    }
    std::ranges::sort(images);
    return images;
}
}

int main(int argc, char** argv) {
    try {
        const auto arguments = parseArguments(argc, argv);
        const auto config = polaris::common::loadConfig(arguments.config);
        polaris::detector::BeaconDetector detector(config.detector);
        fs::create_directories(arguments.output / "overlays");
        std::ofstream csv(arguments.output / "detections.csv");
        std::ofstream json(arguments.output / "detections.jsonl");
        if (!csv || !json) throw std::runtime_error("cannot create result files");
        csv << "frame_id,image,detected,confidence,center_x_px,center_y_px,"
               "candidate_blobs,matched_leds,rejected_blobs,rms_px,processing_ms\n";

        const auto images = findImages(arguments.input);
        std::uint64_t frame_id = 0;
        std::size_t detected_count = 0;
        for (const auto& path : images) {
            cv::Mat image = cv::imread(path.string(), cv::IMREAD_GRAYSCALE);
            if (image.empty()) {
                std::cerr << "Skipping unreadable image: " << path << '\n';
                continue;
            }
            const auto now = std::chrono::system_clock::now();
            polaris::camera::Frame frame{
                frame_id++, std::chrono::steady_clock::now(), now, image};
            const auto result = detector.detect(frame);
            detected_count += result.detected ? 1U : 0U;
            csv << result.frame_id << ',' << path.string() << ','
                << result.detected << ',' << result.confidence << ','
                << result.center_px.x << ',' << result.center_px.y << ','
                << result.candidate_blob_count << ',' << result.matched_led_count << ','
                << result.rejected_blob_count << ',' << result.reprojection_error_px
                << ',' << result.processing_time_ms << '\n';
            json << "{\"frame_id\":" << result.frame_id
                 << ",\"image\":\"" << path.filename().string()
                 << "\",\"detected\":" << (result.detected ? "true" : "false")
                 << ",\"confidence\":" << result.confidence
                 << ",\"center_x_px\":" << result.center_px.x
                 << ",\"center_y_px\":" << result.center_px.y
                 << ",\"matched_led_count\":" << result.matched_led_count
                 << ",\"processing_time_ms\":" << result.processing_time_ms << "}\n";
            cv::imwrite(
                (arguments.output / "overlays" /
                 (std::to_string(result.frame_id) + "_" + path.filename().string())).string(),
                detector.drawDebugOverlay(image, result));
        }
        std::cout << "Processed " << images.size() << " images; detected "
                  << detected_count << "; output=" << arguments.output << '\n';
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "polaris-offline: " << error.what() << '\n';
        return 1;
    }
}
