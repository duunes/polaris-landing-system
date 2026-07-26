#!/usr/bin/env bash
set -euo pipefail

project_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
exec "${project_dir}/build/landing-core/polaris-landing-core" \
  "${project_dir}/landing-core/config/camera.yaml"
