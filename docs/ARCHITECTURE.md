# Polaris architecture and delivery plan

## Rationale

The flight-critical path is one C++ process so raw frames can move as immutable,
reference-counted buffers without serialization. Every queue is bounded and has
an explicit policy. Detection uses `latest frame wins`: low latency is more
valuable than processing stale frames. Recording uses a separate durable queue:
loss visibility is more valuable than latency, but it must never stall landing.

Python owns network storage, databases, and replay because those operations are
not deterministic and benefit from mature clients. IPC is an asynchronous,
non-blocking ZeroMQ PUSH/PULL channel with a small C++ send high-water mark.
When it is full, C++ records a metric and retains the already atomic local file;
the recorder later reconciles orphan files. This makes "no silent loss" concrete
without introducing real-time back-pressure.

## Complete target layout

```text
polaris-landing-system/
├── README.md
├── docs/
│   ├── ARCHITECTURE.md
│   └── TROUBLESHOOTING.md
├── landing-core/
│   ├── CMakeLists.txt
│   ├── config/{camera,detector,lidar,fusion,mavlink}.yaml
│   ├── include/polaris/
│   │   ├── camera/{frame,frame_ring_buffer,camera_service}.hpp
│   │   ├── detector/{blob,beacon_detection,beacon_detector,matcher}.hpp
│   │   ├── pose/{calibration,coordinate_frames,pose_estimator}.hpp
│   │   ├── lidar/{lidar,uart_lidar,lidar_parser}.hpp
│   │   ├── fusion/{landing_estimate,sensor_fusion}.hpp
│   │   ├── mavlink/{connection,publisher,telemetry}.hpp
│   │   ├── ipc/{protocol,recorder_client}.hpp
│   │   ├── recording/{atomic_image_writer,capture_policy}.hpp
│   │   └── common/{bounded_queue,config,health_monitor,time}.hpp
│   ├── src/
│   │   ├── main.cpp
│   │   ├── camera/
│   │   ├── detector/
│   │   ├── pose/
│   │   ├── lidar/
│   │   ├── fusion/
│   │   ├── mavlink/
│   │   ├── ipc/
│   │   ├── recording/
│   │   └── common/
│   └── tests/{unit,integration,fixtures,benchmarks}/
├── recorder/
│   ├── pyproject.toml
│   ├── requirements.txt
│   ├── config.yaml
│   ├── recorder/{main,ipc_client,minio_uploader,influx_writer,retry_queue,models,config}.py
│   └── tests/
├── offline/
│   ├── pyproject.toml
│   └── polaris_offline/{cli,dataset,evaluator,overlay}.py
├── deploy/systemd/{polaris-landing-core,polaris-recorder}.service
└── scripts/{install-deps,build,run-phase1,install}.sh
```

Directories beyond the Phase-1 files are contracts for later phase gates, not
pretend implementations.

## Data flow

```text
OV9281 -> Camera thread -> immutable FrameRingBuffer
                              | latest
                              v
                         Detector thread -> Pose -> Fusion -> MAVLink TX
                              |              ^       ^          |
                              |              |       |          v
                              |          calibration LiDAR   ArduPilot
                              v                      telemetry
                    atomic local JPEG
                              |
                    non-blocking IPC event
                              v
                  durable Python retry queue
                         |             |
                       MinIO        InfluxDB
```

The raw frame is never read from JPEG. JPEG compression runs in the recording
worker after detection has released the critical path. Events are emitted only
after `.part.jpg` has been flushed/validated and atomically renamed.

## Threads, ownership, and queues

| Thread | Owns | Input | Output and overflow policy |
|---|---|---|---|
| Camera | capture handle, writable acquisition buffer | OV9281 | Ring of N immutable frames; oldest overwritten |
| Detector | detector scratch buffers | newest ring frame | Single latest detection; stale frames skipped |
| LiDAR | UART and parser state | serial bytes | Atomic/mutex-protected latest valid sample |
| MAVLink RX | FC UART parser | MAVLink bytes | Bounded latest telemetry per message class |
| MAVLink TX | encoder and TX schedule | latest fused estimate | Skip stale/invalid; never block main loop |
| Recording | JPEG scratch and filesystem | bounded capture jobs | Reject with explicit counter/log; source remains observable |
| Recorder IPC | socket | bounded event queue | `DONTWAIT`; persist/reconcile on disconnect |
| Health | read-only metric snapshots | subsystem counters | Periodic structured status |

`std::jthread` and stop tokens control lifetime. The composing application owns
services; services own their threads and join in destructors. Published values
are immutable snapshots. No thread retains a writable `cv::Mat` after publish.

## Time and coordinate systems

Capture and fusion use `steady_clock` for age/delta calculations. Unix epoch
nanoseconds from `system_clock` are for correlation and storage only. A
time-synchronization component will map MAVLink boot time into the monotonic
domain and reject mappings after clock discontinuities.

- OpenCV camera: `+x right`, `+y down`, `+z forward`.
- ArduPilot body FRD: `+x forward`, `+y right`, `+z down`.
- ArduPilot local NED: `+x north`, `+y east`, `+z down`.

With a perfectly forward-aligned camera, camera-to-body axis remapping is:

```text
[x_body]   [ 0  0  1] [x_camera]
[y_body] = [ 1  0  0] [y_camera]
[z_body]   [ 0  1  0] [z_camera]
```

The actual calibrated rigid transform `T_body_camera` supersedes that nominal
matrix. Poses are transformed with full rotation matrices/quaternions; Euler
angles are output only. LiDAR height uses the transformed ray endpoint and its
body/NED vertical component, not a scalar cosine shortcut.

## IPC protocol v1

UTF-8 JSON is sent as one ZeroMQ message. Required envelope:

```json
{
  "protocol_version": 1,
  "message_type": "capture_event",
  "message_id": "01J...",
  "timestamp_ns": 1721941234567890123,
  "payload": {}
}
```

Message types are `capture_event`, `heartbeat`, `health_status`, `ack`, and
`error`. `capture_event.payload` includes the fields in the specification plus
`flight_id`, `monotonic_time_ns`, image size/checksum, algorithm version, and
configuration hash. `ack` contains `message_id` and durable-queue state.
`error` contains `message_id`, stable `code`, retryable boolean, and detail.

Limits: 1 MiB message, 1,000 C++ events, 10,000 in-memory recorder items, and an
on-disk SQLite queue bounded by configured bytes/free-space floor. Heartbeat is
1 Hz; disconnected after 3 misses. Queue overflow is always logged/counted and
local capture reconciliation prevents silent loss.

## Build dependencies

Runtime/core: Raspberry Pi OS 64-bit, GCC 12+ or Clang 15+, CMake 3.20+,
OpenCV 4.5+, GStreamer 1.x with `libcamerasrc`, yaml-cpp, spdlog, Eigen3,
MAVLink C headers, libzmq/cppzmq, pthreads, and later a serial library or POSIX
termios. Tests use CTest (and Catch2 when the larger suite is introduced).

Recorder: Python 3.11+, pyzmq, pydantic, PyYAML, minio, influxdb-client,
tenacity, and SQLite from the standard library. Offline adds OpenCV/NumPy,
pandas, and scikit-learn.

## Implementation phases and gates

1. **Implemented:** CMake, validation, logging, CameraService, frame ring,
   live view, synthetic source/detector. Gate: build, unit test, synthetic
   sustained run, clean signal shutdown.
2. **Implemented:** blob features/filtering, geometric/RANSAC pattern matcher,
   overlays, bounded candidate selection, and local offline player. Current
   gate passes synthetic positive/outlier and negative tests. Field acceptance
   still requires a labelled OV9281 precision/recall dataset and the surveyed
   as-built LED coordinates.
3. Calibration, `solvePnPRansac`, LM refinement, reprojection/inlier validation,
   camera/body transform. Gate: pose and frame-transform golden tests.
4. UART LiDAR/parser, attitude-aware ray transform, bounded robust fusion,
   MAVLink RX. Gate: recorded-data time alignment and fault injection.
5. fresh-only `LANDING_TARGET`, watchdog, atomic JPEG writer, ZeroMQ IPC.
   Gate: SITL landing-target integration and recorder-disconnect soak.
6. Python recorder, MinIO/Influx, durable retries, systemd and deployment.
   Gate: power-loss recovery, service independence, Pi 5 benchmark >=30 FPS
   and typical detector latency <20 ms.

Each phase is merged only while all previous tests still build and pass.
