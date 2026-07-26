# Polaris Landing System

Polaris is split at a hard reliability boundary:

- `landing-core/` is the bounded, C++20 real-time path. Camera acquisition,
  detection, pose, fusion, and MAVLink never wait for storage or a network.
- `recorder/` and `offline/` are Python reliability/analysis paths. They may
  retry indefinitely without applying back-pressure to flight-critical work.

Phases 1 and 2 are implemented: validated YAML configuration, structured
logging, single-owner camera service, timestamped RAM ring, reconnecting
GStreamer/libcamera capture, latest-frame-wins processing, full blob metrics and
filters, fixed/Otsu/adaptive thresholding, morphology, subpixel centers, robust
15-LED geometric matching, overlays, an offline CLI, and synthetic tests.

Detailed design and phase gates are in [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md).

## Live web visualization

The browser UI follows the existing `camirtest` interaction model without
opening the camera a second time. Start core and web server together:

```bash
./scripts/run-live-web.sh
```

Then open `http://raspberrypi.local:8080/` or the Pi's IP address. Endpoints:

- `/stream.mjpg` — live detector overlay
- `/snapshot.jpg` — latest atomic JPEG
- `/api/status` — detector and camera metrics
- `/health` — stream freshness
- `/annotate` — freeze a frame and click the 15 LED centers to learn a pattern

Orange boxes are accepted blobs, yellow points their centers, green circles
matched LEDs, and the magenta cross is the accepted beacon center. The C++
publisher has a latest-only handoff and performs resize/JPEG/filesystem work in
its own worker at 10 FPS. Python only serves `/tmp/polaris-web`; it never owns
the OV9281.

On `/annotate`, click the center LED first and all remaining LEDs in a stable
documented LED-ID order. Undo/clear controls allow corrections. Saving writes
`landing-core/config/learned_pattern.yaml` atomically and archives the clicked
pixel coordinates plus a reference image under `web/annotations/`. Restart the
landing core after saving. The learned coordinates are normalized 2D geometry
for Phase-2 matching only; they are not a substitute for surveyed metric 3D
coordinates used by Phase-3 pose estimation.

## Raspberry Pi 5 build

```bash
sudo ./scripts/install-deps.sh
./scripts/build.sh
./scripts/run-phase1.sh
```

The checked-in configuration uses a synthetic camera and is safe on developer
machines. For OV9281 operation, set `camera.backend: gstreamer`. The default
generated pipeline is:

```text
libcamerasrc ! video/x-raw,format=GRAY8,width=1280,height=800,framerate=60/1
  ! appsink drop=true max-buffers=1 sync=false
```

Whether `GRAY8` is exposed depends on the installed libcamera/GStreamer
versions. Override `camera.pipeline` when the platform advertises a different
raw format. Verify it first with `gst-launch-1.0`.

To enable the live window, set `application.display: true`. Headless services
must leave it false.

## Current commands

```bash
cmake -S landing-core -B build/landing-core -DCMAKE_BUILD_TYPE=Release
cmake --build build/landing-core --parallel
ctest --test-dir build/landing-core --output-on-failure
./build/landing-core/polaris-landing-core landing-core/config/camera.yaml
./build/landing-core/polaris-offline \
  --input /mnt/polaris-camera/captures/flight_001 \
  --config landing-core/config/camera.yaml \
  --output results/run_001
```

## Phase-1/2 acceptance

- The camera is owned and opened only by `CameraService`.
- Published `cv::Mat` data is immutable; ring reads copy only its reference-
  counted header.
- The ring is bounded and `closestTo()` is based on monotonic capture time.
- Detection consumes only the newest frame and cannot build an unbounded queue.
- Camera read failures are counted and trigger reopen.
- No detector failure or absent beacon escapes the processing loop.
- Matching requires model geometry and at least ten unique LED assignments;
  point count by itself cannot produce a detection.
- RANSAC rejects false correspondences, and candidate count is bounded before
  matching for deterministic negative-image behavior.
- Offline results include CSV, JSONL, and annotated overlays.
- SIGINT/SIGTERM joins the camera thread cleanly.

Phase 2 does not yet publish flight-control data. Never connect this build as
an active precision-landing source.
