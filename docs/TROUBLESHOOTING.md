# Troubleshooting

## Camera does not open

Confirm that libcamera sees the OV9281, then inspect GStreamer formats:

```bash
rpicam-hello --list-cameras
gst-inspect-1.0 libcamerasrc
gst-launch-1.0 libcamerasrc ! videoconvert ! fakesink
```

Set a known-good pipeline in `camera.pipeline`. A repeated open failure is not
fatal: the camera thread remains degraded and retries at `reopen_delay_ms`.

## No display

The service is headless by default. Set `application.display: true` only in a
desktop session with a valid display environment. Display is diagnostic and
must remain disabled in deployment.

## CMake cannot find a package

Run `scripts/install-deps.sh`. Raspberry Pi OS package names can vary by
release; verify `opencv4`, `yaml-cpp`, and `spdlog` with `pkg-config` or the
package manager. MAVLink and ZeroMQ are not required until later phases.

## Synthetic source consumes too much CPU

Use a Release build. Synthetic frame creation intentionally writes a full image
at the configured rate; lower width, height, or FPS for non-benchmark tests.
