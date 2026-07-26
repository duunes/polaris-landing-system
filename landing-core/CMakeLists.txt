cmake_minimum_required(VERSION 3.20)
project(polaris_landing_core VERSION 0.1.0 LANGUAGES CXX)

option(POLARIS_BUILD_TESTS "Build unit tests" ON)
option(POLARIS_ENABLE_NATIVE_OPTIMIZATION "Enable -march=native" OFF)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

find_package(Threads REQUIRED)
find_package(OpenCV 4.5 REQUIRED COMPONENTS core imgproc highgui videoio calib3d imgcodecs)
find_package(yaml-cpp REQUIRED)
find_package(spdlog REQUIRED)
find_package(Eigen3 3.3 REQUIRED NO_MODULE)

add_library(polaris_core
    src/camera/frame_ring_buffer.cpp
    src/camera/camera_service.cpp
    src/detector/beacon_detector.cpp
    src/detector/geometric_matcher.cpp
    src/web/debug_frame_publisher.cpp
    src/common/config.cpp
)
target_include_directories(polaris_core PUBLIC include)
target_link_libraries(polaris_core
    PUBLIC ${OpenCV_LIBS} yaml-cpp spdlog::spdlog Eigen3::Eigen Threads::Threads)
target_compile_options(polaris_core PRIVATE
    -Wall -Wextra -Wpedantic -Wconversion -Wshadow)
if(POLARIS_ENABLE_NATIVE_OPTIMIZATION)
    target_compile_options(polaris_core PRIVATE -march=native)
endif()

add_executable(polaris-landing-core src/main.cpp)
target_link_libraries(polaris-landing-core PRIVATE polaris_core)

add_executable(polaris-offline src/offline_main.cpp)
target_link_libraries(polaris-offline PRIVATE polaris_core)

install(TARGETS polaris-landing-core polaris-offline RUNTIME DESTINATION bin)
install(DIRECTORY config/ DESTINATION etc/polaris)

if(POLARIS_BUILD_TESTS)
    enable_testing()
    add_executable(frame_ring_buffer_test tests/frame_ring_buffer_test.cpp)
    target_link_libraries(frame_ring_buffer_test PRIVATE polaris_core)
    add_test(NAME frame_ring_buffer COMMAND frame_ring_buffer_test)
    add_executable(beacon_detector_test tests/beacon_detector_test.cpp)
    target_link_libraries(beacon_detector_test PRIVATE polaris_core)
    add_test(NAME beacon_detector COMMAND beacon_detector_test)
endif()
