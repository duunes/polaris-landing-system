#!/usr/bin/env bash
set -euo pipefail

sudo apt-get update
sudo apt-get install -y \
  build-essential cmake pkg-config \
  libopencv-dev libyaml-cpp-dev libspdlog-dev libeigen3-dev \
  libgstreamer1.0-dev gstreamer1.0-tools \
  gstreamer1.0-libcamera libcamera-dev
