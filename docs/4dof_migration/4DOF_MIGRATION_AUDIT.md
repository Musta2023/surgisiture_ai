# SURGISUTURE AI — Phase 0 Pre-Migration Audit Report (6-DOF → 4-DOF)

**Date:** 2026-12-16  
**Workspace:** `/home/team/surgisuture_ws`  
**Host Environment:** NVIDIA Jetson Nano (`aarch64`, Linux `6.8.12-1029-tegra`, ROS 2 Jazzy, Python `3.12.3`)  
**Git Baseline:** Branched cleanly from `main` @ `e8c1509` (`tailscale tunnel`) → **`feature/surgisuture-4dof-migration`**  
**Author / Integration Lead:** Mustapha Laaraj  

---

## 1. Executive Summary & Backup / Baseline State

This document records the complete pre-migration audit of the SURGISUTURE AI workspace prior to migrating the robotic arm from **6-DOF + Gripper** (`J1 → J2 → J3 → J4 → J5 → J6 → Gripper`) to **4-DOF + Gripper** (`J1 → J2 → J3 → J6 → Gripper`, permanently removing `J4` and `J5` while retaining original identifier `J6`).

### Repository & Safety State
- **Pre-migration Git status:** Clean working tree on `main` (`e8c1509`). Zero uncommitted user changes were modified or lost.
- **Migration branch created:** `feature/surgisuture-4dof-migration` (active).
- **Historical 6-DOF assets preserved:** `SURGISUTURE_Assemblage_V2.step` (46.7 MB), `src/surgisuture_description/urdf/surgisuture_arm.urdf`, `src/surgisuture_description/urdf/surgisuture_arm_sim.urdf`, all visual/collision STLs, and `datasets/surgisuture_episodes/mission_001/` remain intact and will NOT be deleted.
- **Host toolchain verified:** `gz` (Gazebo Harmonic `/opt/ros/jazzy/opt/gz_tools_vendor/bin/gz`), `xacro`, `colcon`, `pytest`, `matplotlib`, `scipy`, `numpy`, `yaml`, and `weasyprint` (PDF export) are all installed.
- **Baseline Automated Test Suite (Pre-Migration): `82 / 82 PASSED` (`0` failures)**
  - `surgisuture_bringup` (pytest): **3 / 3**
  - `surgisuture_dashboard_bridge` (pytest): **29 / 29**
  - `surgisuture_learning` (pytest): **1 / 1**
  - `surgisuture_mission` (pytest): **1 / 1**
  - `surgisuture_teleop` (pytest): **23 / 23**
  - `surgisuture_vision` (pytest): **1 / 1**
  - `surgisuture_vision_remote` (pytest): **14 / 14**
  - `surgisuture_control` (`test_joint_safety_guard`, GTest): **3 / 3**
  - `surgisuture_hardware` (`test_protocol_codec`, `test_transport_crc`, GTest): **7 / 7**

---

## 2. Existing ROS 2 Workspace Packages & Dependency Graph

The workspace contains **13 ROS 2 packages** under `/home/team/surgisuture_ws/src`, plus top-level directories `cad/`, `firmware/`, `datasets/`, `docs/`, `model/`, `reports/`, and `scripts/`.

| # | Package | Build Type | Internal Dependencies | Role | 4-DOF Impact |
|---:|---|---|---|---|---|
| 1 | `surgisuture_interfaces` | `ament_cmake` | *(none)* | Custom `.msg`, `.srv`, `.action` | **Low** (all arrays are dynamic `[]`; update doc comments / add optional 4-DOF helpers if needed) |
| 2 | `surgisuture_description` | `ament_cmake` | *(none)* | URDF, Xacro, meshes, `joint_limits.yaml`, RViz display & slider GUI | **CRITICAL** (Phase 1–2: new 4-DOF Xacro/URDF, inertia/mass, limits, slider GUI, preserve 6-DOF history) |
| 3 | `surgisuture_hardware` | `ament_cmake` (C++) | `surgisuture_interfaces` | C++ CRC16 codec & ESP32 bridges (`esp32_master_bridge`, `esp32_comm_test_bridge`) | **Low** (channel-indexed frames; verify compatibility) |
| 4 | `surgisuture_control` | `ament_cmake` (C++) | `surgisuture_interfaces` | C++ `JointSafetyGuard` (dynamic vector limits) | **Low** (dimension-agnostic `std::vector`; add 4-DOF test coverage) |
| 5 | `surgisuture_moveit` | `ament_cmake` | `surgisuture_control`, `surgisuture_description` | Placeholder MoveIt 2 config (`srdf/`, `config/`, `launch/` `.gitkeep`) | **Low** (update/prepare 4-DOF SRDF & kinematics config cleanly if populated) |
| 6 | `surgisuture_simulation` | `ament_cmake` | `surgisuture_control`, `surgisuture_description`, `surgisuture_interfaces` | Gazebo Harmonic worlds, `ros2_control` YAML, `kinematics.py`, FEM co-sim, 15-stage suturing mission | **CRITICAL** (Phase 5, 6, 11: controllers, physics, servo_mass, 4-DOF FK/Jacobian/IK, workspace & mission re-evaluation) |
| 7 | `surgisuture_teleop` | `ament_python` | `surgisuture_interfaces`, `surgisuture_simulation` | Physical 3-DOF commissioning stack (`master_serial_bridge`, `slave_serial_bridge`, `physical_teleop_mapper`, `hardware_safety_manager`) & Gazebo `master_teleop_node` | **HIGH** (Phase 7–9: preserve validated J1/J2/J3, add config-driven J6 disabled-by-default, remove J4/J5 from `master_params.yaml` & `master_slave_mapping.yaml`) |
| 8 | `surgisuture_mission` | `ament_python` | `surgisuture_interfaces` | 20-state Mission FSM (`fsm_engine.py`, `mission_fsm_node.py`) | **Medium** (Phase 11: verify feasibility gates & rejection reporting) |
| 9 | `surgisuture_learning` | `ament_python` | `surgisuture_interfaces` | 20 Hz LeRobot/ACT `episode_recorder_node` & `episode_schema.py` | **HIGH** (Phase 12: remove hardcoded 6-joint arrays, version schema `v3_4dof` so 6-DOF & 4-DOF datasets never mix) |
| 10 | `surgisuture_vision` | `ament_python` | `surgisuture_interfaces` | Vision package skeleton | **None** |
| 11 | `surgisuture_vision_remote` | `ament_python` | `surgisuture_dashboard_bridge`, `surgisuture_interfaces`, `surgisuture_vision` | Remote NVIDIA Spark Vision AI client, RGB plane transformer, validator | **Medium** (Phase 11: integrate 4-DOF reachability & orientation admissibility checks; preserve Spark model untouched) |
| 12 | `surgisuture_dashboard_bridge` | `ament_python` | `surgisuture_bringup`, `surgisuture_interfaces`, `surgisuture_teleop` | Bidirectional `/ws/robot` + legacy `/ws/twin` + REST + Jetson FastAPI command server | **HIGH** (Phase 10: `[J1, J2, J3, static_J4, static_J5, J6]` compatibility mapping, `twin_pose_v2` gated proposal, J6 physical support when enabled) |
| 13 | `surgisuture_bringup` | `ament_python` | 10 internal packages | Launch files, `joint_calibration.yaml`, `hardware_commissioning.yaml`, centralized robot config & diagnostics | **HIGH** (Phase 2, 7, 13: single source of truth `robot_config.yaml`, updated calibration & launch files) |

```mermaid
flowchart TD
  IF["surgisuture_interfaces"]
  DESC["surgisuture_description"]
  CTRL["surgisuture_control"]
  HW["surgisuture_hardware"]
  MOVEIT["surgisuture_moveit"]
  SIM["surgisuture_simulation"]
  TELEOP["surgisuture_teleop"]
  MISSION["surgisuture_mission"]
  LEARN["surgisuture_learning"]
  VIS["surgisuture_vision"]
  BRIDGE["surgisuture_dashboard_bridge"]
  VREM["surgisuture_vision_remote"]
  BRING["surgisuture_bringup"]

  CTRL --> IF
  HW --> IF
  MISSION --> IF
  LEARN --> IF
  VIS --> IF
  MOVEIT --> DESC
  MOVEIT --> CTRL
  SIM --> DESC
  SIM --> CTRL
  SIM --> IF
  TELEOP --> IF
  TELEOP --> SIM
  BRING --> DESC
  BRING --> CTRL
  BRING --> HW
  BRING --> SIM
  BRING --> TELEOP
  BRING --> MISSION
  BRING --> LEARN
  BRING --> VIS
  BRING --> MOVEIT
  BRIDGE --> BRING
  BRIDGE --> TELEOP
  BRIDGE --> IF
  VREM --> BRIDGE
  VREM --> VIS
  VREM --> IF
```

---

## 3. Complete ROS 2 Nodes, Topics, Services & Actions Inventory

### 3.1 Executable Nodes (30 total across workspace)

| Package | Executables / Scripts |
|---|---|
| `surgisuture_description` | `joint_state_gui.py` (+ `robot_state_publisher`, `rviz2`) |
| `surgisuture_hardware` | `esp32_comm_test_bridge` (C++), `esp32_master_bridge` (C++) |
| `surgisuture_simulation` | `robot_spawner.py`, `silicone_model_spawner.py`, `needle_spawner.py`, `suture_target_publisher.py`, `needle_attachment_manager.py`, `contact_monitor.py`, `silicone_fem_cosim_node.py`, `suturing_mission_controller.py`, `workstation_tf_broadcaster.py` |
| `surgisuture_teleop` | `master_slave_teleop_node`, `master_teleop_node`, `teleop_calibrate_axes`, `teleop_benchmark`, `physical_master_bridge`, `physical_slave_bridge`, `physical_teleop_mapper`, `hardware_safety_manager`, `joint_calibration_tool`, `physical_telemetry_logger`, `plot_commissioning_telemetry`, `feedback_noise_analysis`, `teleop_mapping_analysis` |
| `surgisuture_mission` | `mission_fsm_node` |
| `surgisuture_learning` | `episode_recorder_node` |
| `surgisuture_dashboard_bridge` | `dashboard_bridge_node` |
| `surgisuture_vision_remote` | `remote_vision_node` |
| `surgisuture_bringup` | `system_diagnostics_node` |

### 3.2 Key Topics & Message Types

| Domain | Topic | Message Type | Publisher(s) | Subscriber(s) |
|---|---|---|---|---|
| **Robot State (Sim / Viz)** | `/joint_states` | `sensor_msgs/msg/JointState` | `joint_state_broadcaster` (Gazebo), `joint_state_gui.py` (RViz), `physical_teleop_mapper` (opt.) | `robot_state_publisher`, `dashboard_bridge_node` (sim), `episode_recorder_node`, `suturing_mission_controller`, `master_teleop_node` |
| **Gazebo Arm Control** | `/joint_trajectory_controller/joint_trajectory` | `trajectory_msgs/msg/JointTrajectory` | `suturing_mission_controller`, `master_teleop_node` | Gazebo `joint_trajectory_controller` |
| **Gazebo Direct Teleop** | `/forward_position_controller/commands` | `std_msgs/msg/Float64MultiArray` | `master_teleop_node` | Gazebo `forward_position_controller` |
| **Gazebo Gripper** | `/gripper_controller/joint_trajectory` | `trajectory_msgs/msg/JointTrajectory` | `suturing_mission_controller` | Gazebo `gripper_controller`, `episode_recorder_node` |
| **Physical Master** | `/physical_master/telemetry` | `std_msgs/msg/String` (JSON) | `physical_master_bridge` | `physical_teleop_mapper`, `hardware_safety_manager`, `telemetry_logger` |
| **Physical Master JS** | `/physical_master/joint_states`, `/master/joint_states` | `sensor_msgs/msg/JointState` | `physical_master_bridge`, `master_teleop_node` | `episode_recorder_node`, `teleop_benchmark` |
| **Physical Slave FB** | `/physical_slave/telemetry` | `std_msgs/msg/String` (JSON) | `physical_slave_bridge` | `physical_teleop_mapper`, `hardware_safety_manager`, `dashboard_bridge_node`, `telemetry_logger` |
| **Physical Slave JS** | `/physical_slave/joint_states` | `sensor_msgs/msg/JointState` | `physical_slave_bridge` | `dashboard_bridge_node` (fallback) |
| **Physical Slave Cmd** | `/physical_slave/command_deg`, `/physical_slave/raw_command` | `std_msgs/msg/String` | `physical_teleop_mapper`, `hardware_safety_manager` | `physical_slave_bridge` |
| **Hardware Health** | `/hardware/esp32_master/status`, `/hardware/esp32_slave/status` | `surgisuture_interfaces/msg/HardwareStatus` | `physical_master_bridge`, `physical_slave_bridge` | `hardware_safety_manager`, `dashboard_bridge_node` |
| **Safety State** | `/hardware/safety_state`, `/hardware/safety_state_detail` | `SafetyState`, `String` (JSON) | `hardware_safety_manager` | `physical_teleop_mapper`, `dashboard_bridge_node`, `telemetry_logger` |
| **Joint Feedback** | `/hardware/joint_feedback`, `/teleop/joint_feedback` | `surgisuture_interfaces/msg/JointFeedbackState` | `physical_slave_bridge`, `physical_teleop_mapper` | `episode_recorder_node` |
| **Vision AI (Spark)** | `/vision/ai_observation`, `/vision/spark_raw_points`, `/vision/prediction_overlay`, `/vision/target_points` | `String`, `String`, `Image`, `SuturingPointPair` | `remote_vision_node` | `dashboard_bridge_node` |
| **FEM Co-Sim & Contact** | `/cosim/reaction_wrench`, `/cosim/interaction_state`, `/cosim/emergence_state`, `/suturing/contact_state`, `/suturing/collision_alarm` | `WrenchStamped`, `String`, `Bool` | `silicone_fem_cosim_node`, `contact_monitor` | `suturing_mission_controller`, `episode_recorder_node`, `mission_fsm_node`, `dashboard_bridge_node` |
| **Dashboard Bridge** | `/dashboard_bridge/health`, `/dashboard_bridge/snapshot` | `std_msgs/msg/String` (JSON) | `dashboard_bridge_node` | Diagnostics / monitoring |

### 3.3 Services & Actions

| Type | Name | Interface | Provider |
|---|---|---|---|
| Service | `/commissioning/hardware_check`, `/commissioning/read_slave_pose`, `/commissioning/capture_slave_home`, `/commissioning/disarm`, `/commissioning/clear_fault` | `std_srvs/srv/Trigger` | `hardware_safety_manager` |
| Service | `/commissioning/arm` | `surgisuture_interfaces/srv/SetArmState` | `hardware_safety_manager` |
| Service | `/commissioning/enable_teleop` | `std_srvs/srv/SetBool` | `hardware_safety_manager` (also called by `dashboard_bridge_node` on `/stop`) |
| Service | `/commissioning/trigger_estop` | `surgisuture_interfaces/srv/TriggerEStop` | `hardware_safety_manager` |
| Service | `/physical_master/capture_home`, `/physical_master/reset_calibration`, `/physical_master/set_arm_lock` | `Trigger`, `SetBool` | `physical_master_bridge` |
| Service | `/physical_slave/hardware_check`, `/read_current_pose`, `/capture_home`, `/disarm`, `/clear_fault`, `/set_teleop_enable`, `/trigger_estop` | `Trigger`, `SetBool`, `TriggerEStop` | `physical_slave_bridge` |
| Service | `/teleop/arm`, `/teleop/disarm`, `/teleop/pause`, `/teleop/resume`, `/calibrate_master_zero` | `std_srvs/srv/Trigger` | `master_teleop_node` |
| Service | `/suturing/needle/attach`, `/release`, `/handoff_to_holder`, `/handoff_to_reposition` | `SetBool`, `Trigger` | `needle_attachment_manager` |
| Service | `/suturing/mission/abort`, `/suturing/fsm/operator_abort`, `/operator_approve`, `/recover`, `/step_trigger` | `std_srvs/srv/Trigger` | `suturing_mission_controller`, `mission_fsm_node` |
| Service | `/learning/start_episode`, `/learning/stop_episode` | `std_srvs/srv/Trigger` | `episode_recorder_node` |
| Action | `/suturing/execute_step` | `surgisuture_interfaces/action/ExecuteSuturingStep` | Reserved simulation action interface (client in `dashboard_bridge_node`) |

---

## 4. Current 6-DOF Kinematics, Joint Ordering, Mass & CAD Geometry Audit

### 4.1 Current 6-DOF Kinematic Chain (`SURGISUTURE_Assemblage_V2.step` / `surgisuture_arm_macro.xacro`)

| # | Joint Name | Parent → Child | Origin `xyz` (m) | Axis | Limits (rad) | Gear Ratio | Embedded Servo on Parent | 4-DOF Fate |
|---:|---|---|---|---|---|---|---|---|
| 0 | `joint_1` (`J1`) | `base_link → link_1` | `(0.000000, 0.000000, 0.135000)` | `[0, 0, 1]` | `[-1.5708, +1.5708]` | `1:1` direct | `J1_90_MG996R` (55 g on `base_link`) | **KEEP** |
| 1 | `joint_2` (`J2`) | `link_1 → link_2` | `(0.000000, 0.000000, 0.000000)` | `[0, 1, 0]` | `[-1.5708, +1.5708]` | `4:1` planetary (20T/60T) | `J2_90_MG996R` (55 g on `link_1`) | **KEEP** |
| 2 | `joint_3` (`J3`) | `link_2 → link_3` | `(0.000000, -0.060000, 0.150000)` | `[0, 1, 0]` | `[-1.5708, +2.0944]` | `7:1` planetary (12T/72T) | `J3_90_MG996R` (55 g on `link_2`) | **KEEP** |
| 3 | `joint_4` (`J4`) | `link_3 → link_4` | `(0.122575, 0.000000, 0.000000)` | `[1, 0, 0]` | `[-1.5708, +1.5708]` | `1:1` direct | `J4_90_MG996R` (55 g on `link_3`) | **REMOVE** *(distal servo on `link_3` becomes `J6` actuator!)* |
| 4 | `joint_5` (`J5`) | `link_4 → link_5` | `(0.053424, +0.030000, 0.000000)` | `[0, 1, 0]` | `[-1.5708, +1.5708]` | `4:1` planetary (20T/60T) | `J5_90_MG996R` (55 g on `link_4`) | **REMOVE** (`link_4` deleted) |
| 5 | `joint_6` (`J6`) | `link_5 → link_6` | `(0.122576, 0.000000, 0.000000)` | `[1, 0, 0]` | `[-1.5708, +1.5708]` | `1:1` direct | `J6_90_MG996R` (55 g on `link_5`) | **KEEP — reconnect `link_3 → link_6`** (`link_5` deleted) |
| — | `gripper_left_finger_joint` | `link_6 → gripper_left_finger_link` | `(0, 0, 0)` | `[0, 1, 0]` | `[0.000, 0.006]` m | Crank-slider (`r=7.5, L=12 mm`) | `P_90_MG996R` (55 g on `link_6`) | **KEEP** |
| — | `gripper_right_finger_joint` | `link_6 → gripper_right_finger_link` | `(0, 0, 0)` | `[0, -1, 0]` | `[0.000, 0.006]` m | Mimic (`1.0×` left) | *(shared)* | **KEEP** |
| — | `tool0_joint` (fixed) | `link_6 → tool0` | `(0.122220, 0.000000, 0.000000)` | fixed | — | — | — | **KEEP** |

### 4.2 Critical CAD Mechanical Finding — `link_3` vs `link_5` Distal Flange Identity

Inspection of `surgisuture_arm_macro.xacro` and `src/surgisuture_simulation/config/servo_mass.yaml` reveals a remarkable CAD fact:
- **`link_3` (`G3`, mass `0.301081 kg`)** houses an `X`-axis direct-drive MG996R servo at local CoM `[0.07508, 0.01019, 0.00000] m` with output flange at **`(0.122575, 0.000000, 0.000000) m`**, axis **`[1, 0, 0]`**.
- **`link_5` (`G5`, mass `0.307424 kg`)** houses the identical `X`-axis direct-drive MG996R servo at local CoM **`[0.07508, 0.01019, 0.00000] m`** with output flange at **`(0.122576, 0.000000, 0.000000) m`**, axis **`[1, 0, 0]`**.
- **Engineering implication:** In the CAD geometry, `link_3` and `link_5` share the exact same distal `X`-axis servo mounting interface to **`0.001 mm`**. Removing `link_4` (`0.305474 kg`) and `link_5` (`0.307424 kg`) and mounting `link_6` directly onto `link_3` via `joint_6`:
  - Preserves `base_link`, `link_1`, `link_2`, `link_3`, `link_6`, `gripper_left_finger_link`, `gripper_right_finger_link`, and `tool0`.
  - Removes **`0.612898 kg`** of structural + actuator mass, including **exactly `2 × 0.055 = 0.110 kg`** of removed arm servos (`J5_90_MG996R` on `link_4` and `J6_90_MG996R` on `link_5`), while the `0.055 kg` servo already integrated into `link_3` (`G3`) seamlessly serves as the `J6` actuator with **zero double-counting**.
  - **New 4-DOF total mass (provisional direct mount, zero extra adapter):** `2.2027 - 0.6129 = 1.5898 kg` (`4 arm servos = 0.220 kg` + `1 gripper servo = 0.055 kg` = `0.275 kg` total servos).
  - *Note:* If the real physical assembly uses an additional custom mechanical adapter/spacer or angled bracket between `link_3` and `link_6`, its exact transform and mass must be parameterized and confirmed (see Section 8).

### 4.3 Preliminary 4-DOF Reachability & Orientation Coupling Finding

Shortening the chain by `link_4 + link_5` removes **`176.000 mm`** along `+X` (`53.424 + 122.576 mm`) and removes the `+30 mm` `Y` offset (`J5_Y_OFF`), leaving `J3_Y_OFF = -60 mm` and `L_forearm_tcp = 122.575 + 122.220 = 244.795 mm`:
- **Maximum 4-DOF horizontal reach** drops from `~571 mm` to **`399.3 mm`** (`393.0 mm` at silicone surface `z = 0.080 m`).
- **Orientation coupling (fundamental 4-DOF kinematics):** Removing `J5` (wrist pitch) couples TCP pitch rigidly to `θ_pitch = q2 + q3`. For any given Cartesian point `(x, y, z)`, `(q1, q2, q3)` has at most 2 discrete solutions (elbow-up/down), so **TCP pitch is determined by `(r, z)`**, leaving only `J6` (`roll`) as an independent end-effector orientation DOF!
- **Workstation impact (`workstation_zones.yaml`):**
  - Existing Zone C silicone pad sits at `X = 0.335..0.375 m, z = 0.080 m` (`90–95%` of 4-DOF max reach!), where achievable downward TCP pitch collapses to **`+17.2°..+29.9°`** (shallow, near elbow-straight singularity, tight `link_6` clearance).
  - Moving the silicone pad inward to **`r = 200–260 mm`** restores **`+46.5°..+55.0°`** downward pitch (`0.81–0.96 rad`, matching the surgical needle insertion geometry) with strong manipulability! This will be quantified rigorously in Phase 6 and Phase 11.

---

## 5. Hardware Interfaces & Embedded Firmware Audit

### 5.1 Active Physical 3-DOF Stack (Validated — Must Be Preserved!)

| Subsystem | File | Current Verified Configuration |
|---|---|---|
| **Master ESP32 (Active 3-DOF)** | `firmware/ESP32_Master_3DOF/ESP32_Master_3DOF.ino` (`M3DOF_2.0.0`) | `kNumJoints = 3`; Pins: `J1=GPIO34 (ADC1_CH6)`, `J2=GPIO35 (ADC1_CH7)`, `J3=GPIO32 (ADC1_CH4)`; 50 Hz CRC16 `$MASTER_STATE`; One Euro filter; NVS `surgi_m3_v1`. |
| **Master ESP32 (Legacy 6-DOF Sim)** | `firmware/master_ros_bridge/master_ros_bridge.ino` | `NUM_JOINTS = 6`; Pins: `J1=34, J2=35, J3=32, J4=33, J5=25, J6=26 (ADC2_CH9, Wi-Fi OFF)`; 100 Hz CRC-8 `T,...` / `R,...` frames. **Confirms Master J6 pin = GPIO26!** |
| **Slave ESP32 (Active 3-DOF)** | `firmware/ESP32_Slave_PCA9685_3DOF/ESP32_Slave_PCA9685_3DOF.ino` (`S3DOF_2.0.0`) | `kNumJoints = 3`; PCA9685 I2C `0x40` (`SDA=21, SCL=22`, 50 Hz); PWM: `CH0=J1, CH1=J2, CH2=J3`, `CH3..CH15 FULL-OFF`; Feedback ADCs: `J1=GPIO26 (ADC2_CH9)`, `J2=GPIO25 (ADC2_CH8)`, `J3=GPIO33 (ADC1_CH5)`; 500 Hz Quiet-Valley filter (`AnalogFeedbackFilter.h`), 3rd-order S-Curve, 13-state safety FSM, 250–600 ms watchdog. |
| **Validated Slave Calibrations** | `src/surgisuture_bringup/config/joint_calibration.yaml` | `J1`: 37-pt sweep `R²=0.99943`, `1:1`; `J2`: 9-pt local cal `R²=0.99003`, `4:1`, gravity-loaded; `J3`: 9-pt local cal `R²=0.98151`, `7:1`, gravity-loaded; `J4, J5, J6, gripper`: `active: false`. |
| **Jetson Serial Ports** | `src/surgisuture_bringup/config/hardware_commissioning.yaml` | Master: `/dev/serial/by-path/...-0:2.4:1.0-port0` (`/dev/ttyUSB0`); Slave: `/dev/serial/by-path/...-0:2.3:1.0-port0` (`/dev/ttyUSB1`); `115200` baud; explicit `$ID_REQ` verification; single owner per port. |
| **Dashboard Bridge** | `src/surgisuture_dashboard_bridge/` | Live-validated on `ws://100.74.181.15:8000/ws/robot` (5–16 ms Tailscale RTT), OpenAPI v0.2.0 aligned, `dashboard_joint_directions: [1.0, 1.0, -1.0, 1.0, 1.0, 1.0]`, 6-element `joints` payload `['J1_Pivot'..'J6_Pivot']`. |

---

## 6. Files Requiring Modification (Complete Scan: 42 Files with 6-DOF/J4/J5 Refs + 8 Physical 3-DOF Files)

| Phase | Target Files | Nature of Required Migration |
|---|---|---|
| **Phase 1 (URDF/Xacro)** | `src/surgisuture_description/urdf/surgisuture_arm_macro.xacro`, `surgisuture_ros2_control.xacro`, `surgisuture_gazebo.xacro`, `surgisuture_arm.urdf.xacro`, new `surgisuture_arm_4dof.urdf` / `surgisuture_arm_4dof_sim.urdf` (preserve `surgisuture_arm.urdf` & `surgisuture_arm_sim.urdf` as historical 6-DOF references!), `src/surgisuture_description/config/joint_limits.yaml`, `scripts/joint_state_gui.py`, `launch/display.launch.py`, `README.md` | Remove `joint_4`, `joint_5`, `link_4`, `link_5`; connect `link_3 → joint_6 → link_6`; parameterize provisional adapter offset/mass; update 4-DOF + gripper sliders & ros2_control interfaces; keep historical 6-DOF URDFs untouched. |
| **Phase 2 (Central Config)** | New `src/surgisuture_bringup/config/robot_config.yaml` (+ Python loader), `src/surgisuture_bringup/config/joint_calibration.yaml`, `hardware_commissioning.yaml` | Single source of truth: `arm_dof: 4`, `active_arm_joints: [joint_1, joint_2, joint_3, joint_6]`, `removed_joints: [joint_4, joint_5]`, `transmission_ratios: {joint_1: 1.0, joint_2: 4.0, joint_3: 7.0, joint_6: null}` (blocks J6 physical activation until confirmed!). |
| **Phase 3–4 (ROS 2 & Interfaces)** | `surgisuture_interfaces` (verify & add compatibility docs/helpers if needed), `surgisuture_control/test/test_joint_safety_guard.cpp`, `surgisuture_moveit/` (populate/align 4-DOF SRDF & kinematics config), `surgisuture_bringup/system_diagnostics_node.py` | Ensure canonical 4-DOF `[joint_1, joint_2, joint_3, joint_6]` JointState ordering (plus separate gripper joints when applicable), zero J4/J5 in active controllers/states. |
| **Phase 5 (Gazebo Harmonic)** | `src/surgisuture_simulation/config/surgisuture_controllers.yaml`, `physics.yaml`, `servo_mass.yaml`, `launch/gazebo.launch.py`, `launch/surgical_training.launch.py`, `scripts/robot_spawner.py` | Update `joint_trajectory_controller` & `forward_position_controller` to `[joint_1, joint_2, joint_3, joint_6]`, update self-collision adjacent pairs (`[link_3, link_6]`), update servo mass budget (`4 × 55 g = 220 g` arm + `55 g` gripper), validate stability under gravity in live `gz sim`. |
| **Phase 6 (Kinematics)** | `src/surgisuture_simulation/surgisuture_simulation/kinematics.py` | Implement exact 4-DOF FK (`J1, J2, J3, J6`), exact **`6 × 4`** spatial TCP Jacobian, task-constrained damped least-squares IK (position XYZ + J6 roll priority, explicit pitch-coupling & reachability checks, clean failure return on unreachable poses), workspace/singularity analysis script & plots. |
| **Phase 7–9 (Physical HW & Teleop)** | `firmware/ESP32_Master_4DOF/` (new versioned firmware preserving `ESP32_Master_3DOF`), `firmware/ESP32_Slave_PCA9685_4DOF/` (new versioned firmware preserving `ESP32_Slave_PCA9685_3DOF`), `src/surgisuture_teleop/config/master_params.yaml`, `master_slave_mapping.yaml`, `surgisuture_teleop/{serial_protocol,master_serial_bridge,slave_serial_bridge,physical_teleop_mapper,hardware_safety_manager,master_teleop_node,joint_calibration_tool,teleop_calibrate_axes,telemetry_logger}.py`, `test/test_physical_commissioning.py`, `test/test_master_teleop_node.py` | Preserve 100% of J1/J2/J3 validated loop & regression tests; remove J4/J5 channels; add config-driven J6 channel (Master `GPIO26`, Slave PCA9685/ADC TBD) **disabled & locked** until hardware commissioning passes; support 3-joint AND 4-joint serial frames cleanly with single gearbox conversion. |
| **Phase 10 (Dashboard Bridge)** | `src/surgisuture_dashboard_bridge/config/dashboard_bridge.yaml`, `surgisuture_dashboard_bridge/{config,joint_converter,schemas,dashboard_bridge_node}.py`, `scripts/test_synthetic_twin_stream.py`, tests | Maintain 6-element compatibility `[J1, J2, J3, 0.0, 0.0, J6]` (static J4/J5 placeholders, never artificial motion, J6 physical when validated / static until then), add gated `twin_pose_v2` schema (`arm_dof: 4`, `joint_names: ["J1","J2","J3","J6"]`) inactive until Dashboard backend confirmation. |
| **Phase 11 (Vision & Mission)** | `src/surgisuture_vision_remote/surgisuture_vision_remote/{coordinate_transformer,observation_validator}.py`, `src/surgisuture_simulation/scripts/suturing_mission_controller.py`, `config/workstation_zones.yaml`, `config/suture_targets.yaml` | Add 4-DOF reachability & orientation feasibility validation to Vision AI targets; re-evaluate complete 15-stage suturing sequence in simulation; document orientation limits and proposed workstation placement adjustments; keep physical `/execute_stitch` locked (`HTTP 409`). |
| **Phase 12 (Episode Recording)** | `src/surgisuture_learning/config/episode_recorder.yaml`, `surgisuture_learning/{episode_schema,episode_recorder_node}.py` | Update canonical joints to `[joint_1, joint_2, joint_3, joint_6]`, eliminate hardcoded `6` array widths, version dataset schema to `surgisuture_lerobot_v3_4dof` with `robot_architecture_version`, `calibration_version`, `joint_names`, `gripper_source`, and `saturation_flags`. |
| **Phase 13–14 (Launch, Tests, Docs & PDF)** | `src/surgisuture_bringup/launch/*.launch.py`, `docs/4dof_migration/*.md`, consolidated PDF report | Separate launch modes cleanly (all physical modes disarmed by default), run full automated test + Gazebo validation suite, generate all 8 markdown docs + diagrams + consolidated PDF. |

---

## 7. Features That Must Be Preserved Untouched

1. **Validated physical J1/J2/J3 control pipeline:** ESP32 500 Hz Quiet-Valley ADC filtering (`AnalogFeedbackFilter.h`), 3rd-order jerk-limited S-Curve trajectory generator, CRC16-CCITT framing, 13-state safety FSM, bumpless arming, watchdog (`HOLD_CURRENT_POSE` for gravity-loaded J2/J3), and verified per-servo calibrations (`J1 R²=0.99943`, `J2 R²=0.99003`, `J3 R²=0.98151`).
2. **Verified transmission ratios applied exactly once:** `J1 = 1:1`, `J2 = 4:1`, `J3 = 7:1` (never double-divided!).
3. **Zero-motion startup & manual arming:** Physical robot never auto-arms, never auto-homes to 0°/90°, and never auto-recovers from E-stop/faults.
4. **Simulation vs hardware isolation:** Launching RViz/Gazebo must NEVER open ESP32 serial ports or enable physical execution (`execution_mode=disabled`, HTTP 409 / WS `refuse_commissioning_3dof` → updated to `refuse_commissioning_4dof` / `refuse_commissioning`).
5. **Live Tailscale Dashboard Bridge & Remote NVIDIA Spark Vision AI:** Bidirectional `/ws/robot` (5–16 ms RTT, verified OpenAPI v0.2.0 enums, J3 Dashboard sign alignment), Spark GPU Funnel HTTPS inference (zero changes to Spark model), non-blocking isolation from 50 Hz control loop.
6. **Historical 6-DOF assets & datasets:** `SURGISUTURE_Assemblage_V2.step`, `surgisuture_arm.urdf`, `surgisuture_arm_sim.urdf`, `ESP32_Master_3DOF.ino`, `ESP32_Slave_PCA9685_3DOF.ino`, and `datasets/surgisuture_episodes/mission_001/`.
7. **Deformable silicone FEM co-simulation, needle holder, and reposition station** in `surgisuture_simulation`.

---

## 8. Missing Mechanical & Hardware Information (Explicit Assumptions & Confirmations Needed)

> **IMPORTANT:** The prompt referenced an *"attached CAD image illustrating the intended mechanical simplification"*, however **no image file was attached** to the request and no new 4-DOF STEP file exists in `/home/team/surgisuture_ws` (only `SURGISUTURE_Assemblage_V2.step` from 2026-12-05).

The following physical details are currently **unconfirmed** and will be modeled as **explicitly flagged provisional values** (with physical activation locked) until confirmed by the mechanical / hardware lead:

| # | Missing Engineering Parameter | Current Authoritative Reference | Provisional Assumption for Phase 1–6 (Flagged `provisional: true`) | Physical Safety Gate |
|---|---|---|---|---|
| 1 | **`link_3 → joint_6` mounting transform** (axial offset, lateral offset, pitch tilt, or custom adapter bracket?) | `SURGISUTURE_Assemblage_V2.step`: `link_3` ends in an `X`-axis direct-drive servo flange at `(0.122575, 0, 0) m` — identical (`0.001 mm`) to `link_5`'s flange (`0.122576, 0, 0) m` | Direct coaxial mount at `xyz="0.122575 0.0 0.0"`, `rpy="0 0 0"`, `axis="1 0 0"`, parameterized via `j6_adapter_length_m` (default `0.0 m`) & `j6_adapter_mass_kg` (default `0.0 kg`) | Marked `geometry_validated: false` until updated 4-DOF CAD/STEP is provided |
| 2 | **`J6` mechanical transmission ratio** | 6-DOF CAD `joint_limits.yaml` & `servo_mass.yaml` list `J6` as `1:1` direct drive MG996R | Kinematics/URDF uses `1:1`; centralized `robot_config.yaml` sets physical `transmission_ratios.joint_6: null` | **Physical J6 activation strictly blocked** while `transmission_ratio` is `null` or `calibration_validated: false` |
| 3 | **Slave ESP32 `J6` PCA9685 channel & ADC feedback GPIO** | Currently `CH0=J1, CH1=J2, CH2=J3` and `GPIO26=J1, GPIO25=J2, GPIO33=J3` (`CH3..CH15 FULL-OFF`). Note: `GPIO34`/`GPIO35`/`GPIO32` are free ADC1 pins on Slave! | Proposed non-renumbered assignment: `CH5` (preserving old slot 5) or `CH3` (TBD by wiring), feedback ADC on `ADC1` (`GPIO32` or `GPIO34`, avoiding ADC2!). Kept **disabled** until verified. | J6 PWM forced FULL-OFF until physical wiring & passive ADC readback pass |
| 4 | **Gripper physical Slave PCA9685 channel, Master input & feedback** | CAD uses `P_90_MG996R` driving crank-slider `r=7.5 mm, L=12 mm` (`0..12 mm` opening); `episode_recorder.yaml` notes no physical gripper position sensor | `gripper_has_position_sensor: false`; Dashboard & episode recorder explicitly label gripper state as `unavailable` / `commanded` (never fabricated!) | Gripper inactive on physical hardware until commissioned independently |
| 5 | **Master ESP32 `J6` potentiometer pin** | Operator updated physical wiring (2026-12-16): **`J6 → GPIO25 (ADC2_CH8, Wi-Fi/BT OFF)`** (supersedes legacy `GPIO26`) | Configured as `GPIO25` with mandatory `btStop()` + Wi-Fi OFF in `ESP32_Master_4DOF.ino` & `robot_config.yaml`; `J4 (GPIO33)` and `J5` disabled | Verify live ADC voltage bounds (`0.160..3.120 V`) in Stage 1 passive test |
| 6 | **3D-printed link filament & infill %** | Assumed effective density `1150 kg/m³` in `robot_model_audit.md` | Retain CAD-derived inertias for untouched `base_link..link_3` and `link_6`; flag density as provisional | Weigh physical printed links when assembled if dynamic torque accuracy is needed |
| 7 | **4-DOF Workstation placement (Zones B, C, D)** | Old 6-DOF silicone pad at `X = 0.350 m` lies at `~95%` of 4-DOF max reach (`393 mm`) with shallow pitch (`+17°..+30°`) | Evaluate BOTH original coordinates AND an inward-shifted 4-DOF workstation proposal (`r ≈ 220–270 mm`) in Phase 6 & 11 | Document exact reachability envelope & orientation limitations honestly |

---

## 9. Migration Risks & Mitigations Matrix

| # | Risk | Severity | Impact | Mitigation |
|---|---|---|---|---|
| R1 | **Breaking working J1/J2/J3 physical teleoperation or losing verified calibrations** | **CRITICAL** | Regression on real hardware or unsafe jump | Preserve `ESP32_Master_3DOF.ino` & `ESP32_Slave_PCA9685_3DOF.ino` intact; create versioned 4-DOF firmware; preserve all 23 `surgisuture_teleop` regression tests & J1/J2/J3 calibration coefficients untouched. |
| R2 | **Double-counting MG996R servo mass (`+55 g` or `+220 g`) in 4-DOF URDF** | **HIGH** | Corrupted Gazebo DART dynamics & gravity torque | Verified `link_3` (`G3`) ALREADY includes its `55 g` distal servo; removing `link_4` (`-0.3055 kg`, incl. `J5` 55 g) + `link_5` (`-0.3074 kg`, incl. `J6` 55 g) yields exact `4 × 55 g = 0.220 kg` arm servos + `0.055 kg` gripper servo with zero double-counting. |
| R3 | **Double gearbox conversion on J2 (4:1), J3 (7:1), or J6** | **CRITICAL** | 4× or 7× runaway displacement or wrong Digital Twin angle | Enforce centralized `robot_config.yaml` + single-conversion invariant; retain cross-check vs `robot_meas_rad` and unit tests asserting zero double-reduction. |
| R4 | **Breaking Imad's live Dashboard `/ws/robot` contract** | **HIGH** | HTTP 422 / WS rejection or broken 3D Digital Twin | Keep 6-element compatibility vector `[J1, J2, J3, 0.0, 0.0, J6]` active by default (J4/J5 static placeholders); gate `twin_pose_v2` behind explicit opt-in flag until Imad updates backend. |
| R5 | **Unreachable targets or infeasible suturing orientations with 4-DOF** | **HIGH** | Divergent IK solver or fixture collision in Gazebo | Replace 6-DOF IK with task-constrained 4-DOF IK (`6 × 4` Jacobian + explicit pitch coupling + strict residual/singularity/clearance rejection); never force invalid trajectories. |
| R6 | **Silent mixing of 6-DOF and 4-DOF LeRobot training episodes** | **MEDIUM** | Corrupted imitation learning policy training | Bump dataset schema version to `surgisuture_lerobot_v3_4dof`, embed `arm_dof: 4` and `joint_names: ["joint_1", "joint_2", "joint_3", "joint_6"]` in `metadata.json`, keep `mission_001` historical 6-DOF data separate. |
| R7 | **Accidental physical J6 energization before calibration / gear-ratio confirmation** | **CRITICAL** | Hardware collision or servo stall | Enforce `transmission_ratios.joint_6: null` + `active: false` + `calibration_validated: false` lockout in both ROS 2 safety manager and Slave firmware. |
| R8 | **Hardcoded array indexing (`q[5]` for J6, `len == 6` / `len == 3`)** | **HIGH** | `IndexError` or silent joint swap (e.g. writing J6 to J4 slot!) | Replace index assumptions with explicit name-based lookups (`joint_1`, `joint_2`, `joint_3`, `joint_6`) everywhere internally. |
| R9 | **Duplicate `/joint_states` publishers or Gazebo/hardware cross-talk** | **HIGH** | Oscillating TF tree or unintended hardware motion | Keep simulation, visualization, and physical launch files strictly isolated; enforce single `/joint_states` publisher per launch mode. |
| R10 | **Provisional CAD geometry treated as physically validated** | **MEDIUM** | Positioning error on physical arm | Tag provisional `link_3 → joint_6` geometry explicitly in URDF comments, `robot_config.yaml` (`cad_geometry_validated: false`), and reports until updated 4-DOF STEP is provided. |

---

## 10. Next Phase (Phase 1 — URDF & Xacro Migration) Gate Requirements

Before implementing Phase 1 (`surgisuture_description` 4-DOF URDF/Xacro, inertias, limits, and RViz display):
1. Confirm whether `link_6` mounts **directly coaxially** onto `link_3`'s existing `X`-axis servo flange (`xyz = [0.122575, 0, 0]`, `axis = [1, 0, 0]`) or via a specific adapter offset/orientation (or upload the referenced CAD image / new 4-DOF STEP if available).
2. Confirm whether we should proceed immediately with the **explicitly labeled provisional coaxial model** (`j6_adapter_length_m = 0.0`, easily adjustable in one Xacro/YAML parameter once the new STEP arrives) through Phases 1–14.
3. Optional hardware confirmations for Phase 7 (can remain locked/provisional if not yet wired):
   - Confirmed `J6` mechanical transmission ratio (`1:1` direct drive vs geared).
   - Slave ESP32 `J6` PCA9685 PWM channel & analog feedback ADC GPIO.
   - Gripper Slave PCA9685 PWM channel & Master trigger/potentiometer pin.
