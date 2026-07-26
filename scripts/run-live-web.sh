#!/usr/bin/env bash
set -euo pipefail

project_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
core_pid=""

cleanup() {
  if [[ -n "${core_pid}" ]]; then
    kill -TERM "${core_pid}" 2>/dev/null || true
    wait "${core_pid}" 2>/dev/null || true
  fi
}
trap cleanup EXIT INT TERM

"${project_dir}/build/landing-core/polaris-landing-core" \
  "${project_dir}/landing-core/config/camera.yaml" &
core_pid=$!

python3 "${project_dir}/web/server.py" \
  --host 0.0.0.0 \
  --port 8080 \
  --publish-dir /tmp/polaris-web
