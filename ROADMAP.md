# NervLynx Roadmap

Status as of December 2026 (v0.2.0 plus the unreleased work in [CHANGELOG.md](CHANGELOG.md)).
Everything ticked below is implemented and tested in CI against simulators and stand-ins
for hardware libraries; anything that needs a real robot to prove it has its own unticked line.

## Goals

- Mature distributed runtime mode and multi-node deployment ergonomics.
- Strengthen schema governance across Python and C++ implementations.
- Improve observability, resilience, and security posture for real deployments.

## Quarterly focus (2026)

| Quarter | Focus |
| --- | --- |
| **Q2** | Release automation, changelog discipline, contributor onboarding (`docs/COMMUNITY.md`). |
| **Q3** | Transport hardening, persistent queues, cross-process tests. |
| **Q4** | IDL-first contracts, compatibility reports in CI, richer validation. |

## Milestones

### M1 - Runtime and Transport Hardening
- [ ] Add persistent queue mode for transient transport outages.
- [ ] Add retry/backoff strategy per topic class.
- [ ] Add transport interoperability tests across process boundaries.

### M2 - Contracts and Tooling
- [ ] Add IDL-first contract generation workflow.
- [ ] Add contract compatibility report in CI artifacts.
- [ ] Add richer type validation (nested arrays/maps).

### M3 - Operations and Reliability
- [x] Add circuit breaker strategy for unstable nodes (`LiveRuntime`, `runtime.breaker`).
- [ ] Add checkpoint snapshots with version stamps.
- [ ] Add chaos scenarios for node crash/restart loops.

### M4 - Developer Experience
- [x] Publish getting-started tutorial with one robot pack (`docs/GETTING_STARTED.md`, `make demo`).
- [x] Add benchmark trend reporting in CI (baseline + artifacts).
- [x] Add package release workflow and changelog automation (`docs/RELEASE_PROCESS.md`, `.github/workflows/release.yml`).

### M5 - Live Runtime and Hardware
- [x] Continuous executor with fixed-rate ticks, simulated clock, and per-session run reports (`robot-core run-live`).
- [x] Layered actuator safety: deadman, latched e-stop, watchdog, circuit breaker, stall guard.
- [x] Survive a frozen process: systemd watchdog (restart), a `heartbeat` pin for hardware motor cut-off, and log writes off the control thread.
- [ ] Heartbeat cut-off circuit tested on a real robot.
- [x] GPIO backends and BTS7960/TB6612 skid-steer drive with a simulated plant.
- [x] Live dashboard, teleop, Prometheus metrics, and `robot-core top`.
- [x] Wheel encoder and IMU sensor nodes (`wheel_encoder`, `mpu6050_imu`, `bno055_imu`).
- [ ] Closed-loop wheel speed control.
- [x] Camera source node (picamera2/OpenCV) with frame-rate metrics.
- [x] `nervlynx bringup` (every wired part, the e-stop, the heartbeat, each motor) and `nervlynx identify` (fit the simulator's plant to the real robot) ([docs/BRINGUP.md](docs/BRINGUP.md)).
- [ ] Run `nervlynx identify` on a real rover and publish the before/after fit.
- [ ] Bridge live graphs across processes over `ZmqJsonTransport`.
- [ ] Live executor parity in the C++ runtime.

### M6 - Edge-first, beginner-friendly
Phase 1 (Raspberry Pi 4/5) and most of phase 2 are in:
- [x] Core install is PyYAML + Typer; ZMQ and Cap'n Proto are extras (nothing to compile on a Zero 2 W).
- [x] `hardware.backend: auto` (gpiozero/lgpio on any Pi including the Pi 5, mock elsewhere).
- [x] `nervlynx doctor`, `scan`, `new` (obstacle-avoider, teleop, line-follower, wall-follower, follow-me), `validate`, `sim`, `test`, `run`, `deploy`, `logs`, `pull`, `fleet`, `models`, `bringup`, `identify`.
- [x] `@node` functions in `nodes/*.py`; stale inputs pause the node; `only: sim|robot` for one config in both places.
- [x] 2D sim world with ultrasonic-style range sensors and collisions; dashboard world view, touch joystick, camera streams.
- [x] L298N, HC-SR04, VL53L0X, MPU6050, BNO055, wheel encoder, and camera (picamera2/OpenCV) nodes with mock twins; latest-value topics and a bounded inbox.

Next, in board order:
- [x] Lazy `robot_core` exports: `import nervlynx` loads 5 modules instead of 31 (about 5x faster start-up); built-in drivers load only when a config uses them.
- [ ] Zero 2 W as a first-class target: memory budget, low-res camera profile, self-hosted Pi CI runners.
- [x] Calibration wizard in the dashboard (motor direction, IMU orientation, servo limits) saving per-robot `calibration.yaml`; PCA9685 servos; NMEA GPS; LD19/LD06 and RPLidar with a scan view and a simulated LiDAR; wheel odometry.
- [x] ESP32 link host side: `esp32_link` node, Link v1 JSON-lines protocol, simulated board (`docs/ESP32_LINK.md`).
- [ ] ESP32 firmware tested on hardware (sketch in `firmware/esp32_link/`), browser flashing, wheel PID on the board, Pico build.
- [x] Device mesh with `devices:` and `placement:` over UDP or Zenoh: topic forwarding, camera frames, a robot-wide e-stop, signed messages (`docs/MESH.md`).
- [ ] ESP32 on the mesh (zenoh-pico or the UDP wire format).
- [x] Detector node (ONNX Runtime CPU, Hailo, TensorRT, OpenCV engines; YOLOX models by name), simulated cameras and people, follow-me template, ROS 2 bridge for SLAM/Nav2 (`docs/ROS2.md`).
- [ ] Run the Hailo and TensorRT engines and slam_toolbox/Nav2 through the bridge on real hardware.
- [x] Skills, a plain-language/LLM agent that can only call them, dashboard Talk panel, and on-robot voice, all behind the same safety layers (`docs/AGENTS.md`).
- [x] Teams: `nervlynx fleet` deploys with health checks and automatic rollback, per-robot overlays, over-the-air upgrades, a Pi installer, an SD image workflow, and remote access over Tailscale (`docs/FLEET.md`).
- [x] Claude Code skill for building, testing, and deploying NervLynx projects (`.claude/skills/nervlynx/SKILL.md`).
- [x] Dashboard rejects cross-origin and non-JSON control requests; Zenoh mesh listens on IPv4 by default.
- [x] SD card image on Raspberry Pi OS Lite (Trixie, 64-bit) from the `pi-image` workflow; the installer supports Bookworm and Trixie.
- [ ] First hardware pass of every driver on a Pi 5 (all of them are tested against stand-ins for their libraries so far).

## Good first issues

Issues tagged **`good first issue`** and **`help wanted`** are curated for newcomers. Ideas if none are open:

1. Add one new built-in node plugin and tests.
2. Add a new chaos scenario to `robot_core/chaos.py`.
3. Add one benchmark case to `benchmarks/benchmark_runtime.py`.
4. Improve docs with a transport comparison table.
