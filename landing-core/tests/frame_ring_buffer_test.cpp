#include "polaris/camera/frame_ring_buffer.hpp"

#include <chrono>
#include <iostream>
#include <stdexcept>

namespace {
void require(const bool condition, const char* message) {
    if (!condition) throw std::runtime_error(message);
}
}

int main() {
    using namespace std::chrono_literals;
    using polaris::camera::Frame;
    using polaris::camera::FrameRingBuffer;
    const auto origin = std::chrono::steady_clock::time_point{};
    FrameRingBuffer buffer(2);
    require(!buffer.latest(), "new ring must be empty");
    buffer.push(Frame{1, origin + 10ms, {}, {}});
    buffer.push(Frame{2, origin + 20ms, {}, {}});
    buffer.push(Frame{3, origin + 40ms, {}, {}});
    require(buffer.size() == 2, "ring must remain bounded");
    require(buffer.latest()->frame_id == 3, "latest frame mismatch");
    require(buffer.closestTo(origin + 24ms)->frame_id == 2, "lower closest mismatch");
    require(buffer.closestTo(origin + 39ms)->frame_id == 3, "upper closest mismatch");
    std::cout << "frame_ring_buffer_test passed\n";
}
