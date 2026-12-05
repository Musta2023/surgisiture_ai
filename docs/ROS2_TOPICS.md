# SURGISUTURE AI — ROS 2 Topics & Interfaces

## Implemented Interfaces (`surgisuture_interfaces` — Milestone 1)

### Messages
- `surgisuture_interfaces/msg/JointFeedbackState`: Strictly separates `master_measured_positions`, `follower_commanded_positions`, `follower_estimated_positions`, and `follower_measured_positions` (`has_follower_physical_feedback` must remain `false` for MG996R open-loop servos).
- `surgisuture_interfaces/msg/HardwareStatus`: ESP32 Master/Slave connection state, arming state, watchdog status, sequence/CRC counters, latency, and rate.
- `surgisuture_interfaces/msg/SafetyState`: Operating mode (`MODE_DISARMED`..`MODE_ESTOP`), software/hardware E-stop flags, motion permission, calibration validity, and active faults.
- `surgisuture_interfaces/msg/ServoCalibration`: Per-joint PCA9685 channel, PWM bounds/neutral, radian limits/offset, inversion, and velocity/acceleration caps.
- `surgisuture_interfaces/msg/SuturingPointPair`: Candidate entry/exit 3D points, surface normal, confidence, and `operator_approved` flag.

### Services
- `surgisuture_interfaces/srv/TriggerEStop`: Engage or release the software E-stop latch.
- `surgisuture_interfaces/srv/SetArmState`: Explicit operator-confirmed arming/disarming request.

### Actions
- `surgisuture_interfaces/action/ExecuteSuturingStep`: Supervised suturing step execution goal/feedback/result.

## Active Topics (Milestone 1)

| Topic | Type | Publisher | Notes |
|---|---|---|---|
| `/diagnostics` | `diagnostic_msgs/msg/DiagnosticArray` | `/<ns>/system_diagnostics_node` | Jetson RAM, swap, disk, CPU load, thermal zones (1 Hz default) |
| `/<ns>/safety/heartbeat` | `surgisuture_interfaces/msg/SafetyState` | `/<ns>/system_diagnostics_node` | Baseline `MODE_DISARMED`, `motion_permitted=false` heartbeat |
| `/<ns>/hardware/esp32_master/raw_adc` | `std_msgs/msg/Int32` | `/<ns>/esp32_master_bridge` | Validated 12-bit potentiometer ADC `[0..4095]` from ESP32 A (GPIO 25, 50 Hz) |
| `/<ns>/hardware/esp32_master/status` | `surgisuture_interfaces/msg/HardwareStatus` | `/<ns>/esp32_master_bridge` | Master serial health, watchdog, sequence, CRC errors, measured rate |
| `/<ns>/teleop/joint_feedback` | `surgisuture_interfaces/msg/JointFeedbackState` | `/<ns>/master_slave_teleop_node` | Calibrated `master_measured_positions` & `follower_commanded_positions` (`has_follower_physical_feedback=false`) |
| `/<ns>/hardware/esp32_slave/status` | `surgisuture_interfaces/msg/HardwareStatus` | `/<ns>/esp32_comm_test_bridge` | Bench test serial state, arming, watchdog, sequence, CRC, RTT |
| `/<ns>/hardware/joint_feedback` | `surgisuture_interfaces/msg/JointFeedbackState` | `/<ns>/esp32_comm_test_bridge` | Commanded vs. open-loop estimated position (`has_follower_physical_feedback=false`) |
| `/<ns>/comm_test/target_angle` | `std_msgs/msg/Float64` | Operator / test CLI | Subscribed by `/<ns>/esp32_comm_test_bridge` (radians, clamped & rate-limited) |

## Active Services (Bench Communication Test)

| Service | Type | Server | Notes |
|---|---|---|---|
| `/<ns>/comm_test/set_arm_state` | `surgisuture_interfaces/srv/SetArmState` | `/<ns>/esp32_comm_test_bridge` | Explicit operator-confirmed arm/disarm |
| `/<ns>/comm_test/trigger_estop` | `surgisuture_interfaces/srv/TriggerEStop` | `/<ns>/esp32_comm_test_bridge` | Software E-stop latch (immediately disarms & blocks motion) |
