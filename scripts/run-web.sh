#!/usr/bin/env bash
set -euo pipefail

project_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
exec python3 "${project_dir}/web/server.py" \
  --host 0.0.0.0 \
  --port 8080 \
  --publish-dir /tmp/polaris-web
