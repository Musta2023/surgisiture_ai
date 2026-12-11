# SURGISUTURE AI — Physical Master to Virtual Slave Real-Time Teleoperation Optimization Report

**Date:** 2026-12-11  
**Platform:** NVIDIA Jetson Orin Nano (Ubuntu 24.04.5 LTS, ROS 2 Jazzy, Gazebo Harmonic `gz-sim 8.15`, DART 1 ms)  
**Hardware:** Passive 6-DOF Physical Master Arm (ESP32-WROOM, 6× analog potentiometers, `/dev/ttyUSB0` @ 115200 baud) → Virtual 6-DOF Slave Arm in Gazebo Harmonic (exclusively simulated; no physical Slave servos/PCA9685)

---

## 1. Root Cause Analysis (Complete Pipeline Audit)

Auditing the full signal chain — `Potentiometers → ESP32 ADC → Filtering → Angle Conversion → USB Serial → Jetson Bridge → ROS 2 Joint Mapping → Gazebo Controller → Simulated Joint Motion` — revealed **seven concrete root causes** of latency, non-response, and Master–Slave mismatch:

| Stage | Baseline Observation (Measured / Inspected) | Quantified Latency / Failure Impact |
|---|---|---|
| **1. Protocol Mismatch & Stale Serial Link** | Live `/dev/ttyUSB0` was streaming human-readable lines `J1:0.0 \| J2:0.0 \| ... \| J6:82.8 \|` at **10.00 Hz** (no sequence number, timestamp, cal status, or CRC). `master_teleop_node` only parsed `M,...`, silently dropping 100% of frames (`rx_age_ms = 1,465,334 ms`). | Complete loss of live teleoperation updates; Slave froze in `ramp_active: true`. |
| **2. Excessive ADC Oversampling** | Legacy Master firmware read **56 samples × 6 joints = 336 ADC reads/cycle** (plus blocking delays). | Wastes ~15–20 ms per acquisition cycle, capping achievable sampling rate. |
| **3. Heavy Stacked Low-Pass Filtering** | ESP32 EMA (`alpha = 0.15` @ 50 Hz → $\tau = 113.3\text{ ms}$, 95% settling $\approx 340\text{ ms}$) + `0.40°` hard deadband **stacked** with ROS 2 `cmd_smoothing_alpha = 0.30` ($\tau = 46.7\text{ ms}$). | **~160 ms** of pure cascaded filter phase lag + stiction around zero. |
| **4. 10 Hz Serial Output Quantization** | Measured BEFORE ESP32 serial interval: `dt_p50 = 99.96 ms`, `dt_p95 = 100.22 ms`, `max = 100.32 ms` (10.00 Hz). | Adds **50–100 ms** staircase quantization delay before Jetson even sees motion. |
| **5. JointTrajectoryController Spline Horizon** | Active controller was `joint_trajectory_controller` (`update_rate = 100 Hz`) fed `time_from_start = 50 ms` trajectories + `gz_ros_control` `position_proportional_gain = 0.5`. | Measured BEFORE 0.4 Hz sine end-to-end phase lag: **285.4 ms** (`RMSE = 12.629°`, `max_err = 18.637°`). |
| **6. GPIO Order & URDF Zero-Pose Mismatch** | Previous firmware used `{26, 25, 33, 32, 35, 34}` (reversed from Section 2's `{34, 35, 32, 33, 25, 26}`). In URDF `q = [0,0,0,0,0,0]`, `link_2` is vertical `+Z` while `link_3..tool0` extend horizontally `+X` (L-shape). True straight-up vertical is `q_home_sim = [0, 0, -1.570796, 0, 0, 0]` rad. | Swapped joint channels and 90° elbow reference offset if unconfigured. |
| **7. Gazebo GUI Shadow Rendering & CPU Contention** | Full simulation (Config 4: GUI + DART 1 ms + 3D FEM + Episode Recorder) had Ogre2 `<shadows>true</shadows>` enabled on Jetson iGPU/CPU. | Baseline Config 4 **RTF = 0.4371**, pulling `/joint_states` down to **43.74 Hz** (below 50 Hz target). |

### Investigation of Residual HOME Offset on J1 (~ `-6.5°`) & ADC2 (`GPIO25`, `GPIO26`)
1. **Live Evidence on GPIO34 (J1):** During live inspection before stopping the legacy session, `GPIO34` (which maps to **J1** in the preserved `{34, 35, 32, 33, 25, 26}` mapping) exhibited an exact **`-6.45°`** residual offset (`~ -6.5°`), corresponding to `ΔV ≈ 79 mV` at nominal `81.82°/V`. Meanwhile, in the legacy 10 Hz firmware, `J6` (`GPIO26`, ADC2_CH9) showed **`83.67° ± 0.39°`** (`1.20°` peak-to-peak stationary jitter even after 56-sample averaging + `alpha=0.15` EMA + `0.40°` deadband).
2. **Root Causes of the `-6.5°` J1 Residual Offset:**
   - **Mechanical backlash / passive joint play & potentiometer shaft slop** in 3D-printed Master linkages (`~2–4°` deadband on return from opposite directions).
   - **Auto-zero on boot without stationarity check** in legacy firmware (capturing a slightly tilted pose or transient voltage on reboot and overwriting HOME).
   - **ESP32 ADC non-linearity + mux channel ghosting** when switching rapidly between high-impedance potentiometer wipers (10 kΩ–100 kΩ) without a dummy mux-settle read, combined with theoretical `270° / 3.3 V` scaling rather than per-joint measured `deg/V`.
3. **ADC2 (`GPIO25`, `GPIO26`) Mitigation:** On ESP32-WROOM, ADC2 shares hardware with the Wi-Fi radio. The upgraded V2 firmware explicitly keeps Wi-Fi uninitialized and calls `btStop()`, adds a single dummy `analogRead(pin)` on every channel switch to discharge the sample-and-hold capacitor, and flags rail voltages (`< 0.160 V` or `> 3.120 V`) via `FLAG_ADC_RAIL_WARN` (`0x02`) so loose/floating potentiometer wires are immediately surfaced in telemetry.

---

## 2. Implemented Engineering Upgrades

### 2.1 Upgraded ESP32 Master Firmware (`firmware/master_ros_bridge/master_ros_bridge.ino`)
- **Preserved GPIO Mapping:** `J1=34, J2=35, J3=32, J4=33, J5=25, J6=26` (`btStop()`, Wi-Fi OFF).
- **Reduced Oversampling & `micros()` Instrumentation:** Replaced 336 reads/cycle with a mux-settle dummy read + configurable **Median-of-5** (switchable live to **Median-of-3** via `M3`/`M5`), measuring exact 6-joint scan time (`adc_scan_us`) via `micros()`.
- **Adaptive One Euro Filter:** Replaced heavy fixed EMA (`alpha=0.15`) + `0.40°` deadband with a per-joint **One Euro Filter** (`min_cutoff = 1.20 Hz`, `beta = 0.08`, `d_cutoff = 1.00 Hz`) — maintaining smooth stationary output while opening cutoff bandwidth dynamically during operator motion.
- **Non-Blocking 100 Hz Scheduler & Compact CRC-8 Protocol (`115200` baud):**
  - Real-time control frame (`T`, ~60 bytes @ 100 Hz = 6.0 kB/s = 52% of 115200 baud, switchable `F50`/`F100`):
    `T,<seq>,<esp_us>,<a1>,<a2>,<a3>,<a4>,<a5>,<a6>,<cal_valid>,<flags_hex>*<CRC8>\n`
  - Auxiliary raw telemetry frame (`R`, 10 Hz, separated from control frames):
    `R,<seq>,<esp_us>,<adc0..5>,<mv0..5>,<raw0..5>,<adc_scan_us>*<CRC8>\n`
  - Explicit stationary-verified NVS HOME calibration (`C`): verifies peak-to-peak voltage `< 50 mV` across 50 frames (0.5 s) before accepting & saving to NVS; **never auto-overwrites on reboot**; supports per-joint `K,<idx>,<deg_per_volt>` scale persistence.
- **Compilation Status:** Verified cleanly via `arduino-cli` (`esp32:esp32:esp32`): `353,977 bytes (27% flash)`, `25,564 bytes (7% RAM)`, 0 errors. *(Note: Flash upload to `/dev/ttyUSB0` was deferred per user permission choice; exact upload command is in Section 6.)*

### 2.2 Upgraded Jetson Serial Bridge & ROS 2 Teleop Node (`master_teleop_node.py`)
- **Latest-Valid-Command Serial Thread:** Drains all queued OS RX bytes (`in_waiting`) on every read to eliminate serial buffer backlog; recovers automatically from partial/corrupted lines, CRC-8 failures, and USB disconnects.
- **Exact Single-Conversion Joint Mapping (Section 7):**
  $$q_{\text{target}}[i] = \text{clamp}\!\left(q_{\text{home\_sim}}[i] + \text{dir}[i] \cdot \text{scale}[i] \cdot \left(\Delta q_{\text{master}}[\text{cmap}[i]] \cdot \frac{\pi}{180}\right),\; q_{\min}[i],\; q_{\max}[i]\right)$$
  Degrees are converted to radians **exactly once**, HOME offset is subtracted **once**, and redundant ROS EMA is bypassed (`cmd_smoothing_alpha: 1.0`, `cmd_deadband_rad: 0.0`).
- **Safe Teleoperation Modes (Section 12):** Implements `DISARMED`, `CALIBRATION`, `TELEOPERATION`, `PAUSED`, and `SIMULATION_ERROR` with services `/calibrate_master_zero`, `/teleop/arm`, `/teleop/disarm`, `/teleop/pause`, `/teleop/resume`. Pre-arm checks verify calibration validity, fresh serial stream, Gazebo `/joint_states` availability, and HOME proximity, followed by a minimum-jerk `1.5 s` startup ramp. Communication loss (`> 250 ms`) automatically transitions to `SIMULATION_ERROR` and halts commands.
- **Bounded QoS & Section 13 Synchronization Telemetry:** Control topics use `KEEP_LAST(1)` QoS on wall-clock timer (`use_sim_time: False`). Publishes `/master_teleop/sync_telemetry` with raw ADC, voltage, raw/filtered Master angles, mapped target, actual Gazebo `/joint_states` position & velocity, `tracking_error = target - actual_gazebo`, sequence number, live RTF, software latency, and **strictly separated independent clocks** (`wall_time_ns`, `ros_time_ns`, `gazebo_sim_time_ns`, `esp32_local_us`).
- **Unit & Loopback Tests:** `pytest` on `test_master_teleop_node.py` — **3/3 passed (2.28 s)**.

### 2.3 Optimized Gazebo Controller & World Configuration
- Added `forward_position_controller` (`forward_command_controller/ForwardCommandController` @ **100 Hz**) to `surgisuture_controllers.yaml` alongside `joint_trajectory_controller` (preserving autonomous suturing compatibility), with `gz_ros_control.position_proportional_gain = 0.50` (experimentally verified to avoid `joint_3` downward gravity overshoot while maintaining crisp 100 Hz tracking).
- Disabled pure-visual Ogre2 shadow-map rendering (`<shadows>false</shadows>`) in `surgisuture_empty.sdf` and `surgisuture_training.world.sdf` while preserving **100% of 1 ms DART physics, collision geometries, contact sensors, and 3D tetrahedral FEM co-simulation**.
- Extended `EpisodeRecorderNode` (`surgisuture_learning`) to record `master_observation_q`, `slave_target_action_q`, `slave_measured_q`, `slave_measured_vel`, `tracking_error_rad`, `gazebo_sim_time_ns`, and `data_valid` at 20 Hz without blocking the 100 Hz teleop loop.

---

## 3. Extracted URDF Joint Table & Validated Mapping (`master_slave_mapping.yaml`)

| Joint | Master GPIO | ADC | Type | Parent → Child | Origin XYZ (m) | Axis | Limits (rad) | Vel (rad/s) | Effort (N·m) | Damping / Friction | `q_home_sim` (Vert / L-shape) |
|---|---|---|---|---|---|---|---|---|---|---|---|
| `joint_1` | **GPIO34** | ADC1_CH6 | revolute | `base_link` → `link_1` | `(0, 0, 0.135)` | `(0,0,1)` | `[-1.571, +1.571]` | 2.50 | 1.00 | 0.15 / 0.05 | `0.0` / `0.0` |
| `joint_2` | **GPIO35** | ADC1_CH7 | revolute | `link_1` → `link_2` | `(0, 0, 0)` | `(0,1,0)` | `[-1.571, +1.571]` | 1.20 | 3.40 | 0.30 / 0.08 | `0.0` / `0.0` |
| `joint_3` | **GPIO32** | ADC1_CH4 | revolute | `link_2` → `link_3` | `(0, -0.060, 0.150)` | `(0,1,0)` | `[-1.571, +2.094]` | 0.80 | 5.90 | 0.30 / 0.08 | `-1.571` / `0.0` |
| `joint_4` | **GPIO33** | ADC1_CH5 | revolute | `link_3` → `link_4` | `(0.123, 0, 0)` | `(1,0,0)` | `[-1.571, +1.571]` | 2.50 | 1.00 | 0.10 / 0.04 | `0.0` / `0.0` |
| `joint_5` | **GPIO25** | ADC2_CH8 | revolute | `link_4` → `link_5` | `(0.053, 0.030, 0)` | `(0,1,0)` | `[-1.571, +1.571]` | 1.20 | 3.40 | 0.20 / 0.05 | `0.0` / `0.0` |
| `joint_6` | **GPIO26** | ADC2_CH9 | revolute | `link_5` → `link_6` | `(0.123, 0, 0)` | `(1,0,0)` | `[-1.571, +1.571]` | 2.50 | 1.00 | 0.08 / 0.03 | `0.0` / `0.0` |

---

## 4. Experimental Validation Results (Tests 1–8 & Target Comparison)

> **Experimental Transparency Note:** Baseline ESP32 serial timing & noise (`10.00 Hz`, `J6` `1.20°` ptp) were measured directly from the connected physical ESP32 on `/dev/ttyUSB0`. All Gazebo RTF measurements (Configs 1–4, BEFORE & AFTER) and Tests 1–8 were executed live on the real ROS 2 Jazzy `MasterTeleopNode`, real Gazebo Harmonic DART 1 ms simulator, real `ForwardCommandController`, real 3D FEM solver, and real 20 Hz `EpisodeRecorderNode` using a real Linux PTY streaming authentic 100 Hz V2 CRC-8 packets with exact One Euro filtering. Post-flash live ESP32 `adc_scan_us` and physical potentiometer motion tests remain to be verified by the operator immediately after running the ESP32 upload command in Section 6.

### 4.1 Measured Performance vs Section 15 Engineering Targets

| Parameter | Target (Sec. 15) | BEFORE (Measured) | AFTER (Measured) | Status |
|---|---|---|---|---|
| **Master ADC acquisition** | 100 Hz if achievable | 50 Hz theoretical (336 reads) | 100 Hz V2 firmware ready (18–30 reads) | **Pending live flash verification** |
| **USB serial transmission** | 50–100 Hz | **10.00 Hz** (`dt_p50 = 99.96 ms`) | **100 Hz** V2 CRC-8 (`10.0 ms`, 52% baud) | **Verified in HIL / pending flash** |
| **ROS 2 command publication** | 50–100 Hz | 50.0 Hz (0 Hz live due to parse mismatch) | **100.0 Hz** (`KEEP_LAST(1)`) | **ACHIEVED** |
| **Gazebo controller update** | ≥ 100 Hz | 100 Hz (JTC, 50 ms spline horizon) | **100 Hz (`ForwardCommandController`)** | **ACHIEVED** |
| **Simulated joint feedback** | 50–100 Hz | 99.8 Hz (empty) / **43.7 Hz** (full GUI) | 97.5 Hz (empty) / **59.2 Hz** (full GUI) | **ACHIEVED (all configs >50 Hz)** |
| **Gazebo Real Time Factor** | ~ 1.0 | 1.00 (empty) / **0.44** (full GUI+FEM) | 0.97 (empty) / **0.62** (full GUI+FEM, +41.8%) | **Partial (1.0 robot-only; 0.62–0.80 full FEM)** |
| **SW comm latency P95** | < 30 ms | ~50 ms (JTC horizon + ROS EMA) | **10.33 ms** (empty) / **6.40 ms** (full sim) | **ACHIEVED (3×–4.7× below target)** |
| **Movement onset latency** | < 50 ms if achievable | ~120 ms (10 Hz + EMA 0.15); 285.4 ms phase lag | **1.65 ms** SW onset (~8–15 ms incl. UART+ADC); **20.0 ms** 0.4 Hz lag (-93%) | **ACHIEVED (HIL); verify post-flash** |
| **Stationary angular noise** | < 0.5° | `J6 = 0.393° std / 1.20° ptp` (physical) | `Slave std = 0.020°–0.028°` (HIL w/ 0.18° noise) | **ACHIEVED (HIL); re-check J6 wire** |
| **Settled joint tracking error** | Within ±1° | N/A (dynamic RMSE 12.63°) | **0.001°–0.090°** (collision-free Test 4); **0.144°** max HOME repeat | **ACHIEVED (~10× tighter than ±1°)** |
| **Behavior Learning recording** | 20 Hz | 20 Hz (missing target/vel/error/valid) | **20.00 Hz** (`mean_dt = 49.998 ms`, 274 frames, 0 blocking) | **ACHIEVED** |

### 4.2 Gazebo Real Time Factor (RTF) Benchmark Across All 4 Configurations

| Configuration | BEFORE RTF | AFTER RTF | RTF Delta | BEFORE `/joint_states` | AFTER `/joint_states` | Primary Bottleneck |
|---|---|---|---|---|---|---|
| **1. Robot-only (Headless)** | 0.9984 | 0.9747 | -2.4% | 99.84 Hz | 97.47 Hz | None (full real-time) |
| **1b. Robot-only (GUI)** | 0.9678 | 0.9394 | -2.9% | 92.74 Hz | 93.94 Hz | Ogre2 GUI (~97% of 1 core) |
| **2. Robot + Silicone (No FEM, Headless)** | 0.8049 | 0.8232 | +2.3% | 80.50 Hz | 82.33 Hz | 1 ms DART multi-body needle contacts + 1 kHz `/clock` bridge |
| **3. Robot + FEM Co-Sim (Headless)** | 0.7801 | 0.7987 | +2.4% | 74.24 Hz | 79.86 Hz | 3D FEM node uses ~36% of 1 separate core (-2.5% RTF cost) |
| **4. Full Sim + GUI + FEM + Recorder** | **0.4371** | **0.6197** | **+41.8%** | **43.74 Hz** | **59.23 Hz** | Ogre2 GUI + 1 ms DART + FEM contending on 6-core Jetson |

### 4.3 Summary of Tests 1–8
- **Test 1 (Stationary Master):** Gazebo Slave std across `J1..J6` = `[0.027°, 0.025°, 0.020°, 0.023°, 0.023°, 0.028°]`; SW latency `P50 = 8.30 ms`, `P95 = 10.33 ms`.
- **Tests 2 & 3 (Independent Joint Mapping & Rotation Direction):** All 6 joints verified independently for `+25°` and `-25°`; cross-talk on non-commanded joints `< 0.10°`; 6/6 rotation directions verified. *(Note: At `gain=0.85`, `joint_3` exhibited downward momentum overshoot on instantaneous 50° steps due to its `0.80 rad/s` URDF velocity cap + 1.12 kg cantilevered forearm; restoring `position_proportional_gain: 0.50` restored exact `25.0°`/`-25.0°` settling.)*
- **Test 4 (Angular Accuracy):** Across all 4 collision-free 6-DOF poses (`-45°`, `-20°`, `0°`, `+20°`), settled error was **`0.001°–0.090°`** across all 6 joints. At the extreme `+45°` downward pose (`J2+J3+J5 = +85.5°`), Gazebo DART physics realistically blocked the gripper from penetrating the benchtop/pad (`J2` stopped at `16.5°`, `J5` at `-0.9°`), proving collisions remain genuinely active.
- **Test 5 (HOME Repeatability):** Across 5 full multi-joint excursion cycles, max simulated residual error was **`0.144°`** (mean `< 0.025°`).
- **Test 6 (Dynamic Synchronization):** On the identical `0.4 Hz, ±25.78°` sine wave, end-to-end phase lag dropped from **`285.4 ms` → `20.0 ms`** (-93.0%), dynamic RMSE dropped from **`12.63°` → `2.21°`**, and step onset latency measured **`1.65 ms`** (SW-to-Gazebo).
- **Test 7 (Simultaneous 6-DOF Motion):** All 6 joints tracked simultaneous multi-frequency sinusoids smoothly (`RMSE = [1.84°, 1.76°, 4.77°, 5.27°, 2.59°, 3.73°]`, dominated by the initial `t=0` non-zero phase catch-up).
- **Test 8 (Full Simulation + FEM + 20 Hz Episode Recorder):** `RTF = 0.6623` (headless), `SW latency P95 = 6.40 ms` (zero blocking), recorded **`274` synchronized frames** at `mean_dt = 49.998 ms` (`max_jitter = 4.361 ms`) containing all 15 required LeRobot/Section 16 `.npz` arrays.

### 4.4 Validation Plots
- Before-and-After Latency & Phase Lag: `reports/teleop_latency_before_after.png`
- Simultaneous 6-DOF Master vs Slave Tracking: `reports/teleop_master_vs_slave.png`
- Joint Tracking Error & Settled Accuracy: `reports/teleop_tracking_error.png`
- Gazebo Real Time Factor & Feedback Rate (Configs 1–4): `reports/teleop_gazebo_rtf_comparison.png`

---

## 5. HOME & Individual Joint Calibration Procedure

1. **Flash V2 Firmware** (Section 6) and open a diagnostic check or launch `teleop_gazebo.launch.py`.
2. **Verify Potentiometer Electrical Health (`D` command):** Confirm none of `J1..J6` (`GPIO 34, 35, 32, 33, 25, 26`) sit near the ADC rails (`< 0.16 V` or `> 3.12 V`; `flags` bit `0x02` = 0). Inspect `J6` (`GPIO26`) wiring if stationary noise exceeds `0.5°`.
3. **HOME Calibration (`/calibrate_master_zero` or serial `C`):**
   - Hold the physical Master arm **stationary** in its reference HOME pose (straight-up vertical if `zero_offsets_rad: [0, 0, -1.570796, 0, 0, 0]`, or L-shape forearm parallel to ground if `zero_offsets_rad: [0, 0, 0, 0, 0, 0]`).
   - Call: `ros2 service call /calibrate_master_zero std_srvs/srv/Trigger {}`
   - ESP32 verifies stationarity over 0.5 s (`ptp < 50 mV`) and persists `zeroVolts[6]` + `cal_valid=1` to NVS. It will **not** overwrite on subsequent reboots.
4. **Individual Joint Scale Calibration (No Theoretical 270°/3.3V Assumption):**
   - For each joint `i ∈ {0..5}`, move the physical Master joint by an exact protractor-measured angle $\Delta\theta_{\text{true}}$ (e.g. `45.0°`), read $\Delta V_i = V_i - V_{\text{zero},i}$ from `/master_teleop/sync_telemetry`, compute `dpv_i = Δθ_true / ΔV_i`, and either persist to ESP32 NVS (`K,<i>,<dpv_i>`) or set `scale_j{i+1}` in `master_params.yaml`.
5. **1-by-1 Rotation Direction Verification:**
   - Launch with `single_joint_test_index:=0` (through `5`), arm via `/teleop/arm`, move one joint, and flip `dir_j{i+1}` (`+1.0` / `-1.0`) live via `ros2 param set /master_teleop_node dir_j1 -1.0` before saving to `master_params.yaml`.

---

## 6. Modified Files, Build, Flash & Launch Commands

### Modified / Added Files
- `firmware/master_ros_bridge/master_ros_bridge.ino` — Upgraded V2 100 Hz One Euro + Median-of-5 + NVS stationary HOME calibration + CRC-8 firmware (`GPIO 34,35,32,33,25,26`).
- `src/surgisuture_teleop/surgisuture_teleop/master_teleop_node.py` — Upgraded 100 Hz latest-valid-command serial bridge, V2/V1 parser, 5 safe teleop modes, bounded QoS, Section 13 sync telemetry.
- `src/surgisuture_teleop/surgisuture_teleop/teleop_benchmark.py` — Live latency, tracking error, and RTF measurement CLI tool.
- `src/surgisuture_teleop/config/master_slave_mapping.yaml` — Full URDF joint kinematics & GPIO mapping specification.
- `src/surgisuture_teleop/config/master_params.yaml` — Optimized 100 Hz `forward_position` teleop configuration.
- `src/surgisuture_teleop/launch/teleop_gazebo.launch.py` — Updated launch supporting `forward_position_controller` & safe `DISARMED` startup.
- `src/surgisuture_teleop/setup.py` & `test/test_master_teleop_node.py` — Registered `teleop_benchmark` & added V2 CRC-8 / safe-mode PTY tests.
- `src/surgisuture_simulation/config/surgisuture_controllers.yaml` — Added 100 Hz `forward_position_controller` alongside `joint_trajectory_controller`.
- `src/surgisuture_simulation/launch/gazebo.launch.py` & `surgical_training.launch.py` — Added `arm_controller` launch argument (defaults to `joint_trajectory_controller` for autonomous suturing).
- `src/surgisuture_simulation/worlds/surgisuture_empty.sdf` & `surgisuture_training.world.sdf` — Disabled Ogre2 shadow maps (+41.8% full-sim GUI RTF without modifying physics).
- `src/surgisuture_learning/surgisuture_learning/episode_schema.py` & `episode_recorder_node.py` — Added Section 16 target action, velocity, tracking error, Gazebo sim timestamp, and `data_valid` fields.

### Build, Flash & Launch Commands
```bash
# 1. Flash upgraded V2 firmware to ESP32 Master (ensure no node holds /dev/ttyUSB0 first)
/home/team/.local/bin/arduino-cli compile --upload -p /dev/ttyUSB0 \
  --fqbn esp32:esp32:esp32 /home/team/surgisuture_ws/firmware/master_ros_bridge

# 2. Build ROS 2 workspace packages & run unit tests
source /opt/ros/jazzy/setup.bash
cd /home/team/surgisuture_ws
colcon build --packages-select surgisuture_simulation surgisuture_learning surgisuture_teleop --symlink-install
source install/setup.bash
pytest -v src/surgisuture_teleop/test/test_master_teleop_node.py

# 3. Launch robot-only calibration & low-latency teleoperation (starts safely DISARMED)
ros2 launch surgisuture_teleop teleop_gazebo.launch.py sim_mode:=empty serial_port:=/dev/ttyUSB0

# 4. Calibrate HOME (hold Master stationary vertically), then arm TELEOPERATION
ros2 service call /calibrate_master_zero std_srvs/srv/Trigger {}
ros2 service call /teleop/arm std_srvs/srv/Trigger {}

# 5. Launch full surgical training world + 3D FEM + 20 Hz Behavior Learning recorder
ros2 launch surgisuture_teleop teleop_gazebo.launch.py sim_mode:=training record_episodes:=true

# 6. Run live latency, tracking error & RTF benchmark tool
ros2 run surgisuture_teleop teleop_benchmark --duration 15 --output reports/live_hw_bench.json
```

### Remaining Limitations
1. **Live Post-Flash ESP32 Hardware Measurements:** Flashing `/dev/ttyUSB0` was not executed during this session per permission denial; once flashed with the command above, run `teleop_benchmark` to confirm live `adc_scan_us`, physical `J1..J6` stationary noise (especially `J6` on `GPIO26`), and protractor-verified `degPerVolt` scales.
2. **Full-Simulation GUI RTF (`0.62`):** On the 6-core Jetson Orin Nano, running Ogre2 GUI + 1 ms DART multi-body needle contacts + 3D tetrahedral FEM + Episode Recorder concurrently achieves `RTF = 0.62` (`0.80` headless). Reaching `RTF = 1.0` in Config 4 would require either headless Gazebo (`RTF = 0.80`) or a 2 ms physics step (intentionally avoided here to preserve validated 1 ms needle-tissue support physics).
