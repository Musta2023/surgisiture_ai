# SURGISUTURE AI — 4-DOF ROS 2 Interfaces, Topics, Services, Actions & Dataset Schema

- **Document ID**: `4DOF_ROS2_INTERFACES.md`
- **Project**: SURGISUTURE AI
- **Responsible Engineer**: Mustapha Laaraj
- **ROS 2 Distribution**: ROS 2 Jazzy Jalisco

---

## 1. Canonical 4-DOF JointState Contract

All ROS 2 joint positions use **radians**, velocities **rad/s**, and accelerations **rad/s²**.

- **Canonical Arm Joint Names & Order**: `['joint_1', 'joint_2', 'joint_3', 'joint_6']` (`arm_dof = 4`)
- **Removed Joints**: `joint_4` and `joint_5` are **NEVER** published as physical measured joints.
- **Independent Gripper**: `['gripper_left_finger_joint', 'gripper_right_finger_joint']` (meters `[0.0, 0.006] m` in simulation; NO physical position feedback sensor on hardware).
- **No Duplicate Publishers**: Only one source publishes `/joint_states` per launch mode (`display.launch.py` provides `publish_dummy_joints:=false` whenever Gazebo, RViz slave slider GUI, or physical feedback drives `/joint_states`).

---

## 2. Complete ROS 2 Topic Catalog

| Topic | Message Type | Rate | Producer | Consumers | 4-DOF Status & Provenance |
|---|---|---|---|---|---|
| `/joint_states` | `sensor_msgs/msg/JointState` | 20–100 Hz | `joint_state_broadcaster` (Gazebo) or `joint_state_gui` (RViz) or `rviz_slave_slider_gui` | `robot_state_publisher`, `dashboard_bridge`, `episode_recorder` | Strictly `[joint_1, joint_2, joint_3, joint_6]` (+ optional gripper); zero `J4`/`J5` |
| `/physical_slave/joint_states` | `sensor_msgs/msg/JointState` | 50 Hz | `physical_slave_serial_bridge` | `dashboard_bridge`, `robot_state_publisher` | Real measured MG996R articulation angles (rad); never commanded targets |
| `/physical_slave/telemetry` | `std_msgs/msg/String` (JSON) | 50 Hz | `physical_slave_serial_bridge` | `physical_teleop_mapper`, `hardware_safety_manager`, `dashboard_bridge`, `episode_recorder`, `telemetry_logger` | Contains `servo_meas_deg`, `robot_meas_rad`, `feedback_mv`, `pwm_us`, `state_name`, `armed_mask`, `fault_mask` |
| `/physical_master/state` | `std_msgs/msg/String` (JSON) | 50 Hz | `physical_master_serial_bridge` | `physical_teleop_mapper`, `hardware_safety_manager` | 3-DOF or 4-DOF Master rel_deg, mV, raw ADC, `cal_valid`, `sat_mask` |
| `/physical_slave/command_deg` | `std_msgs/msg/String` (JSON) | 50 Hz | `physical_teleop_mapper` | `physical_slave_serial_bridge` | Servo-shaft target degrees after single gearbox multiply & dual clamping |
| `/commissioning/single_joint_target_deg` | `std_msgs/msg/String` (JSON) | 20 Hz | `rviz_slave_slider_gui` / operator CLI | `physical_teleop_mapper` | Single-joint test targets gated by `command_source == SINGLE_JOINT_TEST` |
| `/commissioning/mapping_diagnostics` | `std_msgs/msg/String` (JSON) | 50 Hz | `physical_teleop_mapper` | `dashboard_bridge`, `episode_recorder` | Workspace margins, `clamped` flags, exact saturation reasons |
| `/hardware/safety_state` | `surgisuture_interfaces/msg/SafetyState` | 10 Hz | `hardware_safety_manager` | `dashboard_bridge` | `mode`, `software_estop_active`, `hardware_estop_active`, `motion_permitted`, `active_faults` |
| `/hardware/safety_state_detail` | `std_msgs/msg/String` (JSON) | 10 Hz | `hardware_safety_manager` | `dashboard_bridge`, `rviz_slave_slider_gui`, `episode_recorder` | Detailed 13-state FSM state name, `command_source`, `armed_mask` |
| `/hardware/esp32_master/status` | `surgisuture_interfaces/msg/HardwareStatus` | 10 Hz | `physical_master_serial_bridge` | `hardware_safety_manager`, `dashboard_bridge` | Link health, CRC errors, dropped frames, rate |
| `/hardware/esp32_slave/status` | `surgisuture_interfaces/msg/HardwareStatus` | 10 Hz | `physical_slave_serial_bridge` | `hardware_safety_manager`, `dashboard_bridge` | Link health, PCA9685 `0x40` OK, watchdog, armed mask |
| `/hardware/joint_feedback` | `surgisuture_interfaces/msg/JointFeedbackState` | 50 Hz | `physical_slave_serial_bridge` | Diagnostics / learning | Dynamic `[]` arrays — naturally 3-DOF or 4-DOF |
| `/joint_trajectory_controller/joint_trajectory` | `trajectory_msgs/msg/JointTrajectory` | Event | `suturing_mission_controller` | Gazebo `joint_trajectory_controller` | Strictly `joint_names: [joint_1, joint_2, joint_3, joint_6]` |
| `/forward_position_controller/commands` | `std_msgs/msg/Float64MultiArray` | 100 Hz | `master_teleop_node` | Gazebo `forward_position_controller` | 4-element vector `[J1, J2, J3, J6]` (rad) |
| `/gripper_controller/joint_trajectory` | `trajectory_msgs/msg/JointTrajectory` | Event | `suturing_mission_controller` | Gazebo `gripper_controller` | Independent `[gripper_left_finger_joint, gripper_right_finger_joint]` (m) |
| `/vision/ai_observation` | `std_msgs/msg/String` (JSON) | ~5 Hz | `surgisuture_vision_remote` | `dashboard_bridge` | Validated Spark observations with 4-DOF reachability & coupled pitch checks |
| `/vision/prediction_overlay` | `sensor_msgs/msg/Image` | 2–5 Hz | `surgisuture_vision_remote` | `dashboard_bridge` | Live annotated RGB frame from remote Spark Vision AI |
| `/dashboard_bridge/health` | `std_msgs/msg/String` (JSON) | 1 Hz | `surgisuture_dashboard_bridge` | Monitoring | WS state, RTT, TX/RX counts, staleness |
| `/diagnostics` | `diagnostic_msgs/msg/DiagnosticArray` | 1 Hz | `system_diagnostics_node`, `dashboard_bridge` | Monitoring | Jetson RAM/disk/thermal + bridge health |

---

## 3. Services & Actions

| Interface | Type | Provider | Purpose |
|---|---|---|---|
| `/physical_slave/hardware_check` | `std_srvs/srv/Trigger` | `physical_slave_serial_bridge` | Stage 2 PCA9685 + ADC passive check |
| `/physical_slave/read_current_pose` | `std_srvs/srv/Trigger` | `physical_slave_serial_bridge` | Stage 3 800 ms passive pose stability capture |
| `/physical_slave/capture_home` | `std_srvs/srv/Trigger` | `physical_slave_serial_bridge` | Stage 4 volatile physical session HOME capture |
| `/physical_slave/disarm` | `std_srvs/srv/Trigger` | `physical_slave_serial_bridge` | Immediate FULL-OFF PWM disarm |
| `/physical_slave/clear_fault` | `std_srvs/srv/Trigger` | `physical_slave_serial_bridge` | Re-probe PCA9685 & clear latched faults while disarmed |
| `/physical_slave/trigger_estop` | `surgisuture_interfaces/srv/TriggerEStop` | `physical_slave_serial_bridge` | Latch / release software E-stop (never auto-arms!) |
| `/commissioning/arm` | `surgisuture_interfaces/srv/SetArmState` | `hardware_safety_manager` | Operator-confirmed bumpless arming (respects J6 lock) |
| `/commissioning/enable_teleop` | `std_srvs/srv/SetBool` | `hardware_safety_manager` | Enable teleop / gravity-safe `PAUSED` hold |
| `/commissioning/disarm` | `std_srvs/srv/Trigger` | `hardware_safety_manager` | Full disarm across safety manager & Slave ESP32 |
| `/commissioning/trigger_estop` | `surgisuture_interfaces/srv/TriggerEStop` | `hardware_safety_manager` | Top-level software E-stop |
| `/suturing/execute_step` | `surgisuture_interfaces/action/ExecuteSuturingStep` | Simulation mission server | Gazebo-only suturing execution (blocked in physical modes!) |
| `/learning/start_episode`, `/learning/stop_episode` | `std_srvs/srv/Trigger` | `surgisuture_episode_recorder` | Manual start/stop of `surgisuture_lerobot_v3_4dof` recording |

---

## 4. Custom Interfaces Audit (`surgisuture_interfaces`)

All five existing custom `.msg` files (`JointFeedbackState.msg`, `SafetyState.msg`, `HardwareStatus.msg`, `ServoCalibration.msg`, `SuturingPointPair.msg`), two `.srv` files (`SetArmState.srv`, `TriggerEStop.srv`), and one `.action` file (`ExecuteSuturingStep.action`) already use **unbounded dynamic arrays (`[]`)** rather than fixed-size `[6]` arrays. Zero wire-breaking interface changes were required; every publisher and subscriber now enforces `len == 4` (or `3` during J1–J3 commissioning) with explicit `joint_names`.

---

## 5. Versioned Physical AI Episode Schema (`surgisuture_lerobot_v3_4dof`)

Defined in [`src/surgisuture_learning/surgisuture_learning/episode_schema.py`](../../src/surgisuture_learning/surgisuture_learning/episode_schema.py):

- **Strict Version Separation**: Historical 6-DOF episodes under `datasets/surgisuture_episodes/mission_001/` (`surgisuture_lerobot_v2_fem`, `obs_dim=27`, `action_dim=7`) are preserved untouched. New 4-DOF episodes write to `datasets/surgisuture_episodes_4dof/` with `schema_version = "surgisuture_lerobot_v3_4dof"`, `robot_architecture_version = "surgisuture_4dof_v1"`, `calibration_version = "joint_calibration_4dof_v1"`, `arm_dof = 4`, `joint_names = ["joint_1", "joint_2", "joint_3", "joint_6"]`.
- **Anti-Mixing Enforcement**: `EpisodeWriter.append()` raises `ValueError` if any frame's joint vector length disagrees with `arm_dof`.
- **Aligned `.npz` Arrays**:
  - `observation_state`: shape `(T, 25)` = `[q_slave(4), ee_pose(7), needle_pose(7), reaction_wrench(6), max_def_mm(1)]`
  - `action`: shape `(T, 5)` = `[slave_target_q(4), gripper_cmd(1)]`
  - Full hardware provenance arrays: `master_observation_q (T, 4)`, `slave_measured_q (T, 4)`, `slave_measured_vel (T, 4)`, `servo_shaft_commands_deg (T, 4)`, `servo_shaft_feedback_deg (T, 4)`, `tracking_error_rad (T, 4)`, `saturation_flags (T, 4)`, `comm_latency_ms (T,)`, `data_valid (T,)`, `joint_names (4,)`.
- **Gripper Honesty**: `gripper_measured_position` is forcibly stripped to `None` whenever `gripper_has_position_sensor == False`.
