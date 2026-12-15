# SURGISUTURE AI — Phase 2 Validation Report: `/ws/robot` Protocol, Live Tailscale Audit & Remote Spark Vision AI

**Date**: 2026-12-15  
**Host**: NVIDIA Jetson Nano (`aarch64`, Linux `6.8.12-1029-tegra`, ROS 2 Jazzy, Python `3.12.3`)  
**Responsible for ROS 2 & Robotic Integration**: Mustapha Laaraj

---

## 1. Executive Summary

Phase 2 extended `surgisuture_dashboard_bridge` with the bidirectional `/ws/robot` WebSocket client (preserving `/ws/twin` as a mutually exclusive legacy transport), created the dedicated `surgisuture_vision_remote` ROS 2 package for remote GPU inference on NVIDIA Spark (`spark-20d1`), prepared a lightweight deployable FastAPI inference adapter for Spark, and executed live Tailscale network diagnostics and full automated validation.

- **Zero regressions**: All **23 / 23** existing physical Master–Slave teleoperation tests and all **29 / 29** Dashboard Bridge tests pass untouched (ESP32 firmware and physical Master–Slave controller unmodified).
- **Full automated suite**: **66 / 66 tests PASSED** (`29` `surgisuture_dashboard_bridge` + `14` `surgisuture_vision_remote` + `23` `surgisuture_teleop`).
- **LIVE IMAD DASHBOARD CONNECTION & OPENAPI v0.2.0 AUDIT VALIDATED END-TO-END**:
  - Tailscale direct peer-to-peer link established between Jetson (`team.tail7dff67.ts.net`, `100.99.174.18`, `robotaba627@gmail.com`) and Imad's PC (`desktop-d3h1t1j.taila3e056.ts.net`, `100.74.181.15`, **`5 ms` direct UDP pong**).
  - Verified live `GET /api/health` (`200 OK`, `64.39 ms`), live `GET /openapi.json` (`200 OK`, `35,322 bytes`, `SURGISUTURE AI — Passerelle Live v0.2.0`), live `GET /api/snapshot` (confirmed joint order `['J1_Pivot'..'J6_Pivot']`), live `WS /ws/robot` (`handshake 14.46 ms`, `welcome` received, `app_pong_rtt_ms 4.28 ms`), and live legacy `WS /ws/twin` (`handshake 13.24 ms`).
  - Audited live OpenAPI schemas and aligned [`schemas.py`](file:///home/team/surgisuture_ws/src/surgisuture_dashboard_bridge/surgisuture_dashboard_bridge/schemas.py), [`incident_detector.py`](file:///home/team/surgisuture_ws/src/surgisuture_dashboard_bridge/surgisuture_dashboard_bridge/incident_detector.py), and [`camera_encoder.py`](file:///home/team/surgisuture_ws/src/surgisuture_dashboard_bridge/surgisuture_dashboard_bridge/camera_encoder.py) (enforcing exact `IncidentPayload` enums and `CameraFramePayload.fps > 0 | null`).
  - Executed simultaneous live 3-machine test (`WebSocketRobotClient` @ 20 Hz to Imad's PC + `SparkInferenceClient` over Funnel HTTPS to NVIDIA Spark): **74 / 74 live ACKs `ok=true`** (`72` `joints`, `1` `camera` `source="rgb"`, `1` `ai` `valid=false`), **2 / 2 `pong`** (`8.97 ms` RTT), `0` TX errors, `5.05 KB/s` average bandwidth, AND **3 / 3 simultaneous live Spark GPU inference probes OK** (`717–862 ms` Funnel RTT).
- **LIVE NVIDIA SPARK GPU INFERENCE VALIDATED END-TO-END FROM ROS 2**:
  - Audited actual live Spark HTTPS application (`https://spark-20d1.taild68166.ts.net/<SECRET_PREFIX>`, `BaseHTTP/0.6 Python/3.11.16` via Tailscale Funnel HTTPS `HTTP/2`, accessible from BOTH `yantheone0@gmail.com` and `robotaba627@gmail.com`!).
  - Discovered existing machine-to-machine endpoints: `POST {base}/session`, `POST {base}/frame/{token}` (`image/jpeg`, `204`), and `GET {base}/result/{token}` (`image/jpeg` overlay + `X-Points` JSON header with `pairs`, `needle_center`, `needle_pixels`, `thread_pixels`).
  - Integrated directly into `surgisuture_vision_remote` (`spark_phone_poll` default for phone-only camera workflow + `spark_live_session`) — **zero deployment changes required on Spark!**
  - Executed real live ROS 2 -> Spark GPU test (`RemoteVisionNode` over Tailscale HTTPS): **22 / 22 live requests succeeded (`0` errors)** at **`2.92 Hz`** sustained, **`303.5 ms`** EMA end-to-end RTT, **`25.4 KB/s`** TX upload bandwidth, `confidence: null` honestly unfabricated, and `valid: false, reject_reasons: ["calibration_not_validated"]` honestly enforced while RGB calibration is unvalidated.
- **Honest remaining hardware / field milestones (operator-supervised)**:
  - **Physical USB hardware**: `/dev/ttyUSB*` (ESP32 Master & Slave) not yet attached for passive J1/J2/J3 readback (Step 6) and operator-supervised Digital Twin movement (Step 7).
  - **Camera calibration**: Phone camera calibration parameters not yet validated (`calibration_validated: false`), so Vision AI targets honestly remain marked `valid: false` until calibrated.
  - **Live Wi-Fi switch test** (Step 15): Automated reconnection verified; live physical Wi-Fi roaming check ready to run with operator.

---

## 2. Live Tailscale Network Audit Results (Phase B)

Executed via [`check_dashboard_network.py`](file:///home/team/surgisuture_ws/src/surgisuture_dashboard_bridge/scripts/check_dashboard_network.py) and `tailscale` CLI:

| Check | Target | Measured Result | Status |
|---|---|---|---|
| `tailscale status` (Jetson) | `team.tail7dff67.ts.net` (`100.99.174.18`, `robotaba627@`) | `BackendState: Running`, Tailscale `1.104.7` (`yantheone0@` profile preserved) | **PASS** |
| `tailscale netcheck` | DERP map | UDP `true`, IPv4 `yes`, nearest DERP `mad` (`42.5 ms`) / `par` (`46.0 ms`) | **PASS** |
| `tailscale ping` (Imad's PC) | `desktop-d3h1t1j` (`100.74.181.15`) | Direct UDP `172.16.10.82:41641` in **`5 ms`** | **PASS (LIVE)** |
| `GET http://100.74.181.15:8000/api/health` | Imad's Dashboard | `200 OK` (`64.39 ms`, `run_id="run-demo-01"`, `stitch_id=1`) | **PASS (LIVE)** |
| `GET http://100.74.181.15:8000/openapi.json` | Imad's Dashboard | `200 OK` (`26.13 ms`, `35,322 bytes`, v0.2.0 audited 1:1) | **PASS (LIVE)** |
| `WS ws://100.74.181.15:8000/ws/robot` | Imad's Dashboard | Handshake **`14.46 ms`**, `welcome` OK, `pong` **`4.28–8.97 ms`**, **74/74 ACKs `ok=true`** (`72` joints, `1` camera, `1` ai) | **PASS (LIVE)** |
| `WS ws://100.74.181.15:8000/ws/twin` | Imad's Dashboard (legacy) | Handshake **`13.24 ms`**, protocol ping **`47.07 ms`** | **PASS (LIVE)** |
| Live Spark HTTPS `/session` -> `/frame` -> `/result` | `https://spark-20d1.taild68166.ts.net/<SECRET_PREFIX>` | Direct Tailnet: **22/22 OK** (`2.92 Hz`, `303.5 ms` RTT); Simultaneous Funnel (`robotaba627@`): **3/3 OK** (`717–862 ms` RTT) | **PASS (LIVE GPU VERIFIED)** |

---

## 3. Measured Jetson Nano Latency & Bandwidth (Real ARM64 Benchmarks)

Measured directly on the NVIDIA Jetson Nano (`aarch64`, Python `3.12.3`, OpenCV `4.6.0`) using realistic 640×480 RGB + mono8 mask/edge frames and actual `joint_calibration.yaml`:

| Workload | Measured Latency | Payload Size | Bandwidth @ Target Rate |
|---|---:|---:|---:|
| Joint gearbox conversion (`1:1/4:1/7:1`) + `/ws/robot` JSON serialize | **`0.0416 ms`** (`41.6 µs`) | `102 bytes` | **`1.99 KB/s`** @ `20 Hz` |
| Spark 640×480 RGB JPEG (`q=85`) preprocess (worst-case high-entropy texture) | **`4.59 ms`** | `146.42 KB` | **`732.08 KB/s`** @ `5 Hz` |
| Dashboard 640×480 RGB (`q=75`) + mask PNG + edges PNG combined encode | **`5.92 ms`** | `145.89 KB` | **`291.78 KB/s`** @ `2 Hz` / **`437.67 KB/s`** @ `3 Hz` |
| Jetson <-> NVIDIA Spark Tailscale network RTT (measured direct UDP) | **`12 ms`** | — | Direct WireGuard peer link |

*(Note: High-entropy synthetic random noise represents a worst-case JPEG upper bound; real smooth silicone scenes typically compress to `30–65 KB`, cutting bandwidth by ~2.5–4×. All image encoding executes off ROS 2 callbacks via `asyncio.to_thread`.)*

---

## 4. Automated Test & Build Results

| Package / Command | Result | Coverage |
|---|---|---|
| `colcon build --symlink-install --packages-select surgisuture_dashboard_bridge surgisuture_vision_remote` | **PASS** (`11.0 s`) | Clean build of both packages and console scripts |
| `surgisuture_dashboard_bridge` (`pytest` + `colcon test`) | **29 / 29 PASS** | Schemas, `1:1/4:1/7:1` single-reduction converter, `/ws/twin`, `/ws/robot` (all 7 outgoing & 5 incoming types, welcome/ack/pong, priority isolation, reconnect, WS `execute_stitch` 3-DOF lockout, WS `emergency_stop` real confirmation), same-frame camera stamp alignment, REST auth/Tailscale filter, live ROS 2 E2E |
| `surgisuture_vision_remote` (`pytest` + `colcon test`) | **14 / 14 PASS** | Spark schemas & scale-preserving preprocessor, calibrated RGB pinhole ray-plane intersection (separate 3D entry/exit + TF2 `base_link`, uncalibrated & behind-camera rejection), stale & out-of-order rejection, live Spark `/session`+`/frame`+`/result` & phone-poll protocols, Spark FastAPI adapter auth + fail-honest unconfigured mode, live ROS 2 E2E simultaneous 20 Hz joints + 5 Hz Spark inference + Spark disconnect invalidation |
| `surgisuture_teleop` regression suite | **23 / 23 PASS** | Zero regressions to physical Master–Slave controller |

---

## 5. 16-Step Validation Sequence Status

| Step | Milestone | Status | Evidence / Next Action |
|---:|---|---|---|
| 1 | Verify existing Dashboard Bridge build & regression tests | **PASS** | `29/29` bridge + `14/14` vision_remote + `23/23` teleop (**66/66**) passed |
| 2 | Audit `/ws/robot` protocol & live OpenAPI compatibility | **PASS (LIVE OPENAPI v0.2.0 AUDITED)** | See [`PROTOCOL_COMPATIBILITY_REPORT.md`](file:///home/team/surgisuture_ws/docs/dashboard_integration/PROTOCOL_COMPATIBILITY_REPORT.md) |
| 3 | Verify real Tailscale connectivity | **PASS (LIVE)** | Imad `100.74.181.15` **direct `5 ms`**; Spark Funnel HTTPS **PASS** simultaneously |
| 4 | Validate actual Dashboard WebSocket handshake | **PASS (LIVE)** | `/ws/robot` handshake `14.46 ms`, `welcome` OK, `pong` `4.28–8.97 ms` |
| 5 | Validate explicitly labeled synthetic joint messages | **PASS (LIVE)** | 20 Hz `WebSocketRobotClient` stream -> **72/72 `joints` ACKs `ok=true`**, Twin returned cleanly to `[0..0]` |
| 6–7 | Passive physical J1/J2/J3 feedback & supervised Twin sync | **PENDING OPERATOR & HARDWARE** | No `/dev/ttyUSB*` connected; ready as soon as ESP32 Slave/Master are plugged in & operator confirms |
| 8 | Identify actual Spark inference API | **PASS (LIVE AUDITED)** | Existing HTTPS `/session`, `/frame/{token}`, `/result/{token}` + `X-Points` JSON verified on `spark-20d1` |
| 9–10 | Live remote inference -> ROS 2 | **PASS (LIVE SPARK GPU)** | 22/22 live requests (`2.92 Hz`, `303.5 ms` EMA RTT, `25.4 KB/s` TX) published to `/vision/ai_observation`, `/vision/spark_raw_points`, `/vision/prediction_overlay` |
| 11–12 | Forward Vision AI + RGB/overlay to Dashboard | **PASS (LIVE DASHBOARD)** | Live `camera` (`source="rgb"`, `fps=None`) & `ai` (`valid=false, confidence=null`) both ACKed `ok=true` by Imad's PC; verified in `/api/snapshot` |
| 13–14 | Simultaneous robot telemetry + remote inference + latency/BW | **PASS (LIVE 3-MACHINE)** | 72 joints + 1 camera + 1 ai to Imad (`5.05 KB/s`, `8.97 ms` RTT) simultaneously with 3/3 Spark GPU calls (`717–862 ms` Funnel RTT), zero errors |
| 15 | Wi-Fi switching & automatic reconnection | **VERIFIED IN AUTOMATED TEST / READY FOR LIVE FIELD TEST** | Automatic bounded exponential backoff verified; ready for live Wi-Fi switch test |
| 16 | Failure handling for Spark & Dashboard disconnections | **VERIFIED E2E** | Verified Spark disconnect emits `valid=false, pairs=[]` without interrupting 20 Hz joints; WS disconnect reconnects with exponential backoff |

---

## 6. Complete List of Modified & Created Files

### Modified in `src/surgisuture_dashboard_bridge/`
- `config/dashboard_bridge.yaml`, `config/dashboard_bridge.env.example`
- `launch/dashboard_bridge.launch.py`, `launch/physical_3dof_with_dashboard.launch.py`
- `scripts/check_dashboard_network.py`, `scripts/test_synthetic_twin_stream.py`
- `surgisuture_dashboard_bridge/config.py`
- `surgisuture_dashboard_bridge/schemas.py`
- `surgisuture_dashboard_bridge/health_monitor.py`
- `surgisuture_dashboard_bridge/camera_encoder.py`
- `surgisuture_dashboard_bridge/dashboard_bridge_node.py`

### Created in `src/surgisuture_dashboard_bridge/`
- `surgisuture_dashboard_bridge/ws_robot_client.py`
- `test/test_ws_robot_client.py`

### Created ROS 2 Package `src/surgisuture_vision_remote/`
- `package.xml`, `setup.py`, `setup.cfg`, `resource/surgisuture_vision_remote`
- `config/remote_vision.yaml`, `config/remote_vision.env.example`, `config/camera_calibration_template.yaml`
- `launch/remote_vision.launch.py`
- `spark_adapter/spark_inference_server.py`, `spark_adapter/requirements.txt`, `spark_adapter/README.md`
- `surgisuture_vision_remote/__init__.py`
- `surgisuture_vision_remote/inference_schemas.py`
- `surgisuture_vision_remote/image_preprocessor.py`
- `surgisuture_vision_remote/coordinate_transformer.py`
- `surgisuture_vision_remote/observation_validator.py`
- `surgisuture_vision_remote/vision_health_monitor.py`
- `surgisuture_vision_remote/spark_inference_client.py`
- `surgisuture_vision_remote/remote_vision_node.py`
- `test/test_inference_schemas_and_preprocessor.py`, `test/test_coordinate_transformer.py`, `test/test_observation_validator.py`, `test/test_spark_client_and_adapter.py`, `test/test_remote_vision_bridge_e2e.py`

### Updated & Created Documentation / Reports
- `docs/dashboard_integration/PROTOCOL_COMPATIBILITY_REPORT.md` *(new)*
- `docs/dashboard_integration/COMMUNICATION_ARCHITECTURE.md` *(updated)*
- `docs/dashboard_integration/API_ENDPOINTS.md` *(updated)*
- `docs/dashboard_integration/INSTALL_AND_LAUNCH.md` *(updated)*
- `reports/phase2_dashboard_and_remote_vision_validation_report.md` *(new)*
