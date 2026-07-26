#!/usr/bin/env bash
set -euo pipefail

project_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cmake -S "${project_dir}/landing-core" -B "${project_dir}/build/landing-core" \
  -DCMAKE_BUILD_TYPE=Release
cmake --build "${project_dir}/build/landing-core" --parallel
ctest --test-dir "${project_dir}/build/landing-core" --output-on-failure
