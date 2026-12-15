# SURGISUTURE AI — Audited ROS 2 Topic-to-JSON Mapping Table

Every ROS 2 topic, service, and action listed below was audited directly from `/home/team/surgisuture_ws/src`. Zero hardware topics were invented.

---

## 1. Existing Workspace ROS 2 Interface Audit

| Signal Category | Actual ROS 2 Topic / Service / Action | Message / Interface Type | Producer / Server Node | Rate / Mode | Used by Bridge? |
|---|---|---|---|---|---|
| **Physical Slave Feedback (Primary)** | `/physical_slave/telemetry` | `std_msgs/msg/String` (JSON) | `physical_slave_serial_bridge` | 50 Hz | **YES (Primary)** — reads `servo_meas_deg`, `slave_home_deg`, `has_valid_feedback`, `robot_meas_rad`, `servo_vel_deg_s`, `state_name`, `armed_mask`, `active_faults` |
| **Physical Slave URDF JointState** | `/physical_slave/joint_states` | `sensor_msgs/msg/JointState` | `physical_slave_serial_bridge` | 50 Hz (only when valid) | **YES (Fallback)** — rad->deg ONLY (no gearbox re-division) |
| **Master Positions (Do NOT use for Twin)** | `/physical_master/telemetry`, `/physical_master/joint_states`, `/master/joint_states` | `String` / `JointState` | `physical_master_serial_bridge` | 50 Hz | **NO** — never substituted for physical Slave feedback |
| **Combined Joint Feedback** | `/hardware/joint_feedback`, `/teleop/joint_feedback` | `surgisuture_interfaces/msg/JointFeedbackState` | `slave_serial_bridge`, `physical_teleop_mapper` | 50 Hz | Audited; bridged via `/physical_slave/telemetry` for full shaft+validity metadata |
| **Mapping & Saturation Diagnostics** | `/commissioning/mapping_diagnostics` | `std_msgs/msg/String` (JSON) | `physical_teleop_mapper` | 50 Hz (teleop) | Optional (`report_saturation_incidents`) |
| **Read-Only Local Twin Frame** | `/physical_twin/telemetry` | `std_msgs/msg/String` (JSON) | `physical_teleop_mapper` | 20 Hz | Not required (only active when mapper runs; bridge subscribes directly to slave bridge so passive mode works too!) |
| **Safety State (Standard)** | `/hardware/safety_state` | `surgisuture_interfaces/msg/SafetyState` | `hardware_safety_manager` | 10 Hz | **YES** — `mode`, `motion_permitted`, `software_estop_active`, `hardware_estop_active`, `active_faults` |
| **Safety State (13-State FSM Detail)** | `/hardware/safety_state_detail` | `std_msgs/msg/String` (JSON) | `hardware_safety_manager` | 10 Hz | **YES** — `state_name`, `command_source`, `armed_mask`, `active_faults` |
| **Hardware Comm Health** | `/hardware/esp32_slave/status`, `/hardware/esp32_master/status` | `surgisuture_interfaces/msg/HardwareStatus` | `slave_serial_bridge`, `master_serial_bridge` | 10 Hz | **YES** — `watchdog_triggered`, `status_message` |
| **ESP32 Fault Events** | `/hardware/esp32_slave/fault_events` | `std_msgs/msg/String` (JSON) | `physical_slave_serial_bridge` | Event-driven | **YES** — incident detector |
| **Simulation Joint States** | `/joint_states` | `sensor_msgs/msg/JointState` | Gazebo `joint_state_broadcaster` | 50–100 Hz | **YES (Simulation Mode ONLY)** — J1..J6 + `gripper_left_finger_joint` |
| **Mission Execution Status** | `/suturing/mission_status`, `/suturing/fsm/state` | `std_msgs/msg/String` (JSON) | `suturing_mission_controller`, `surgisuture_mission_fsm` | 5–20 Hz | **YES (Simulation Mode)** |
| **Suture Target Points** | `/suturing/target_points` | `surgisuture_interfaces/msg/SuturingPointPair` | `suture_target_publisher` | 2 Hz (sim) | Audited (YAML sim targets; not Vision AI observations) |
| **Collision Alarm** | `/suturing/collision_alarm` | `std_msgs/msg/Bool` | External / sim detector | Event-driven | **YES** — rising-edge `type="collision"` incident |
| **Camera Image (RGB)** | `/camera/image_raw` | `sensor_msgs/msg/Image` | Camera driver (Logitech C920 RGB, future) | Configurable | **YES (Idle until published)** — encoded as JPEG (`source="rgb"`) |
| **Segmentation Masks / Edges** | `/vision/edges_image`, `/vision/mask_image` | `sensor_msgs/msg/Image` | `surgisuture_vision` (currently skeleton) | Configurable | **YES (Optional, idle until published)** — encoded as PNG |
| **Vision AI Observations** | `/vision/ai_observation` | `std_msgs/msg/String` (JSON) | `surgisuture_vision` (currently skeleton) | Event-driven | **YES (Idle until published; never fabricated)** |
| **Safety Pause Service (Gravity-Safe)** | `/commissioning/enable_teleop` (fallback `/physical_slave/set_teleop_enable`) | `std_srvs/srv/SetBool` | `hardware_safety_manager` / `slave_serial_bridge` | On `POST /stop` | **YES** (`stop_strategy=hold_pose` default) |
| **Safety E-Stop Service** | `/commissioning/trigger_estop` (fallback `/physical_slave/trigger_estop`) | `surgisuture_interfaces/srv/TriggerEStop` | `hardware_safety_manager` / `slave_serial_bridge` | On `POST /stop` | **YES** (`stop_strategy=estop_inhibit`) |
| **Simulation Abort Services** | `/suturing/mission/abort`, `/suturing/fsm/operator_abort` | `std_srvs/srv/Trigger` | `suturing_mission_controller`, `surgisuture_mission_fsm` | On `POST /stop` | **YES (Simulation Mode ONLY)** |
| **Future Stitch Action** | `/suturing/execute_step` | `surgisuture_interfaces/action/ExecuteSuturingStep` | Future / Gazebo action server | On `POST /execute_stitch` | **Simulation Mode ONLY** (defined in `surgisuture_interfaces`; no live server yet) |

---

## 2. Joint-by-Joint Mechanical Conversion Table

Source: [`joint_calibration.yaml`](file:///home/team/surgisuture_ws/src/surgisuture_bringup/config/joint_calibration.yaml) and [`joint_limits.yaml`](file:///home/team/surgisuture_ws/src/surgisuture_description/config/joint_limits.yaml) (CAD: `SURGISUTURE_Assemblage_V2.step`).

Conversion formula applied **exactly once**:

$$q_{\text{robot}} = q_{\text{robot\_home}} + \text{direction} \times \frac{\theta_{\text{servo\_measured}} - \theta_{\text{servo\_home}}}{\text{gear\_ratio}}$$

| Dashboard Index | URDF Joint | Role & Axis | Physical Status | Transmission | Gear Ratio | `servo_to_joint_sign` | `servo_zero_ref_deg` | URDF Limits (deg) | Gravity-Loaded | Dashboard Value Source |
|---:|---|---|---|---|---:|---:|---:|---|---|---|
| `0` | `joint_1` | Base yaw `[0,0,1]` | **Active (Physical)** | Direct drive | `1.0` | `+1.0` | `90.0°` | `[-90°, +90°]` | No | MG996R GPIO26 (`ADC2_CH9`) analog feedback |
| `1` | `joint_2` | Shoulder pitch `[0,1,0]` | **Active (Physical)** | Planetary 20T/60T | **`4.0`** | `+1.0` | `90.0°` | `[-90°, +90°]` | **Yes** | MG996R GPIO25 (`ADC2_CH8`) analog feedback |
| `2` | `joint_3` | Elbow pitch `[0,1,0]` | **Active (Physical)** | Planetary 12T/72T | **`7.0`** | `+1.0` | `90.0°` | `[-90°, +120°]` | **Yes** | MG996R GPIO33 (`ADC1_CH5`) analog feedback |
| `3` | `joint_4` | Forearm roll `[1,0,0]` | **Inactive (3-DOF phase)** | Direct drive (future) | `1.0` | — | — | `[-90°, +90°]` | No | Static visualization ref (`0.0°`, `is_physical=False`) |
| `4` | `joint_5` | Wrist pitch `[0,1,0]` | **Inactive (3-DOF phase)** | Planetary 4:1 (future) | `4.0` | — | — | `[-90°, +90°]` | No | Static visualization ref (`0.0°`, `is_physical=False`) |
| `5` | `joint_6` | Wrist roll `[1,0,0]` | **Inactive (3-DOF phase)** | Direct drive (future) | `1.0` | — | — | `[-90°, +90°]` | No | Static visualization ref (`0.0°`, `is_physical=False`) |
| — | `gripper` | Parallel jaw `0..6 mm` | **Inactive (3-DOF phase)** | Crank-slider (future) | — | — | — | `[0.0, 1.0]` norm | No | Neutral `0.0` in physical 3-DOF; `jaw_m / 0.006` in Gazebo sim |

---

## 3. ROS 2 Field-to-JSON Field Mapping

| Dashboard Endpoint | JSON Field | ROS 2 Source & Field | Notes |
|---|---|---|---|
| `WS /ws/twin` | `type` | Constant `"twin_pose"` | Exact Dashboard contract |
| `WS /ws/twin` | `payload.joints_deg[0..2]` | `/physical_slave/telemetry` -> `servo_meas_deg[0..2]` | Converted once via `1:1 / 4:1 / 7:1` |
| `WS /ws/twin` | `payload.joints_deg[3..5]` | Config `inactive_joints_deg` | Static visualization reference only |
| `WS /ws/twin` | `payload.gripper` | Config `neutral_gripper_value` (`0.0`) | Simulation mode: `/joint_states` `gripper_left_finger_joint / 0.006` |
| `WS /ws/twin` | `payload.suture_progress` | Config `neutral_suture_progress` (`0.0`) | Simulation mode: `/suturing/mission_status` `completed_pairs` |
| `POST /api/ingest/joints` | `position` | Same converted 6-DOF array (`deg` or `rad`) | Respects `REST_JOINTS_UNIT` |
| `POST /api/ingest/joints` | `arm_state_label` | `/hardware/safety_state_detail` `state_name` + `command_source` | Honest French status; never claims `"Point 1 en cours"` during commissioning |
| `POST /api/ingest/joints` | `stamp` | Jetson system UTC clock (`datetime.now(UTC)`) | ISO-8601 `YYYY-MM-DDTHH:MM:SSZ` |
| `POST /api/ingest/ai` | Full `VisionAIIngestPayload` | `/vision/ai_observation` (`std_msgs/String` JSON) | Validated strictly by Pydantic; forwarded only when real node publishes |
| `POST /api/ingest/camera` | `rgb_data_url`, `resolution`, `fps`, `source` | `/camera/image_raw` (`sensor_msgs/Image`) | JPEG encoded in worker thread; honest `source="rgb"` + real measured FPS |
| `POST /api/ingest/camera` | `edges_data_url`, `mask_data_url` | `/vision/edges_image`, `/vision/mask_image` | Lossless PNG when active; omitted when absent |
| `POST /api/ingest/incident` | `type`, `gravite`, `motif`, `action_conseillee`, `stitch_id` | `/hardware/safety_state` `active_faults`, `/hardware/esp32_*/status`, `/suturing/collision_alarm` | Edge-triggered with `15 s` cooldown; zero fabricated J4 sensors |
| `POST /stop` | `ok`, `arret_confirme` | Service `/commissioning/enable_teleop` or `/commissioning/trigger_estop` + confirmed `/hardware/safety_state` & `/physical_slave/telemetry` | `arret_confirme=True` ONLY after live ROS 2 state confirms stop |
| `POST /execute_stitch` | `ok`, `statut`, ... | Blocked in `physical_3dof`; Action `/suturing/execute_step` in `simulation` | Never reaches physical hardware controller |
