# SURGISUTURE AI — Physical 3-DOF Hardware Commissioning Checklist (Tests 1–13)

**Operator**: Mustapha Laaraj & Team  
**Scope**: Physical Master (`USB0`) → Jetson Nano ROS 2 Jazzy → Physical Slave (`USB1`, PCA9685 CH0–CH2, MG996R J1–J3 with Feedback on GPIO26, GPIO25, GPIO33).  
**Rule**: Require explicit operator confirmation at EVERY milestone. Stop immediately on unexpected jump, stick-slip, cable snag, or fault.

---

## Pre-Power Mechanical & Electrical Safety Inspection (Mandatory Before Test 1)
- [ ] Blue circular base is rigidly clamped/fixed to the workbench.
- [ ] Partially assembled yellow/blue Slave arm is mechanically supported (hands/jig ready for gravity-loaded J2 & J3).
- [ ] Servo horns, shaft screws, and 3D-printed housing fasteners verified tight.
- [ ] Mechanical clearances checked around yellow cylindrical assembly and upper joint housing.
- [ ] All servo & analog feedback wires routed so they cannot pinch or wrap across ±5° travel.
- [ ] S-100-5 (5 V / 20 A) servo power distribution verified separate from ESP32 3.3 V/USB logic rail, with common GND.
- [ ] Protection fuse and independent hardware Emergency Stop switch rated and within arm's reach.
- [ ] J4, J5, J6 and gripper are inactive; **NO surgical needle attached**; **NO silicone/FEM contact active**.
- [ ] Personnel clear of moving joints.

---

## Progressive Hardware Validation Tests

### Test 1 — Communication Only (Zero Servo Power / PWM Inhibited)
- [ ] Flash `ESP32_Master_3DOF.ino` to `/dev/ttyUSB0` and `ESP32_Slave_PCA9685_3DOF.ino` to `/dev/ttyUSB1`.
- [ ] Launch `ros2 launch surgisuture_bringup physical_hardware_passive.launch.py`.
- [ ] Verify `/hardware/esp32_master/status` reports `ROLE_MASTER`, ~50 Hz, `crc_errors = 0`.
- [ ] Verify `/hardware/esp32_slave/status` reports `ROLE_SLAVE`, ~50 Hz, `servos_armed = false`, `pwm_us = [0, 0, 0]`.
- **Operator Sign-Off**: `[ ] PASS  [ ] FAIL` — Notes: _______________________

### Test 2 — PCA9685 Detection & Frequency Check (No Arm Motion)
- [ ] Call `/physical_slave/hardware_check`.
- [ ] Confirm PCA9685 detected at I2C address `0x40` (`pca_ok = true`).
- [ ] Confirm all unused channels (CH3–CH15) and CH0–CH2 remain FULL-OFF (`0 us`).
- [ ] (Optional bench check with oscilloscope/logic analyzer): verify 50 Hz frame rate and oscillator accuracy.
- **Operator Sign-Off**: `[ ] PASS  [ ] FAIL` — Notes: _______________________

### Test 3 — Passive Analog Feedback Acquisition (No Movement Authorized)
- [ ] With feedback circuits powered and PWM inhibited, monitor `feedback_v` on GPIO26 (J1), GPIO25 (J2), GPIO33 (J3).
- [ ] Confirm all 3 voltages stay strictly within `0.250 V – 3.050 V` (no rail saturation, no floating pins).
- [ ] Call `/physical_slave/read_current_pose` (Stage 3).
- [ ] Confirm `valid = true` and `std_v < 0.025 V` for all 3 joints.
- [ ] Record measured stationary voltages & estimated angles:
  - J1: ______ V → ______ deg (`std = ______ V`)
  - J2: ______ V → ______ deg (`std = ______ V`)
  - J3: ______ V → ______ deg (`std = ______ V`)
- **Operator Sign-Off**: `[ ] PASS  [ ] FAIL`

### Test 4 — Capture Current Physical HOME (Master & Slave)
- [ ] Call `/physical_slave/capture_home` (Stage 4) → confirm `WAIT_FOR_ARMING`, PWM still `[0, 0, 0]`.
- [ ] Hold Master arm in operator neutral pose and call `/physical_master/capture_home` (Stage 5) → confirm `cal_valid = true`, `rel_deg ≈ [0.0, 0.0, 0.0]`.
- [ ] Confirm initial Slave requested target equals measured Slave HOME (zero initial offset).
- **Operator Sign-Off**: `[ ] PASS  [ ] FAIL`

### Test 5 — Initial Bumpless Enable (One Mechanically Supported Joint at a Time!)
- [ ] Support arm mechanically. Power 5 V servo rail via E-Stop.
- [ ] Arm **J1 only** (`mask=1`), confirm no jump `> 4 deg` and transitions `ARMING -> READY`. Disarm.
- [ ] Arm **J2 only** (`mask=2`) while supporting upper arm, confirm no unacceptable jump. Disarm.
- [ ] Arm **J3 only** (`mask=4`), confirm no unacceptable jump. Disarm.
- [ ] If ANY joint jumps unexpectedly on enable → **STOP**, disarm, calibrate that servo's `vAt0Deg/vAt180Deg` vs `pwmAt0Us/pwmAt180Us` independently!
- **Operator Sign-Off**: `[ ] PASS  [ ] FAIL`

### Test 6 — J1 Individual Low-Speed Test (`COMMISSIONING`: 5 deg/s, 10 deg/s², ±5 deg max)
- [ ] Run `joint_calibration_tool` option `[6]` for **J1 only** (`+2°` or `+3°`, then return to HOME, then `-2°` or `-3°` if clear).
- [ ] Verify smooth motion, rotation direction, actual feedback response, and measured velocity `≤ 10 deg/s`.
- [ ] Confirm no stick-slip or cable snag. Update `joint_calibration.yaml` J1 `rotation_direction` / `calibration_validated` if verified.
- **Operator Sign-Off**: `[ ] PASS  [ ] FAIL`

### Test 7 — J2 Individual Low-Speed Test (Gravity-Loaded Shoulder Pitch)
- [ ] Keep hand/support ready under upper arm. Test **J2 only** with `±2°` around HOME in `ULTRA_SLOW` (`2 deg/s`) or `COMMISSIONING` (`5 deg/s`).
- [ ] Verify gravity holding stability, tracking error, feedback voltage change, and transmission ratio behavior.
- [ ] Disarm carefully while supporting arm!
- **Operator Sign-Off**: `[ ] PASS  [ ] FAIL`

### Test 8 — J3 Individual Low-Speed Test (Upper Joint & Cable Clearance)
- [ ] Test **J3 only** with `±2°` around HOME.
- [ ] Verify upper joint assembly stability, cable clearance, direction, and feedback tracking.
- **Operator Sign-Off**: `[ ] PASS  [ ] FAIL`

### Test 9 — Single-Joint Master–Slave Synchronization (5 deg/s, ±5 deg Envelope)
- [ ] Launch `physical_master_slave_3dof.launch.py arm_joint_mask:=1`.
- [ ] Repeat Stages 2–5, arm J1, enable `PHYSICAL_TELEOP`, gently move Master J1 within ±5°.
- [ ] Confirm Slave J1 follows Master J1 in the correct direction smoothly.
- [ ] Repeat individually for J2 (`arm_joint_mask:=2`) and J3 (`arm_joint_mask:=4`).
- **Operator Sign-Off**: `[ ] PASS  [ ] FAIL`

### Test 10 — Three-Joint Synchronized Teleoperation (J1 + J2 + J3)
- [ ] Proceed ONLY after Tests 6–9 all PASS!
- [ ] Launch `physical_master_slave_3dof.launch.py arm_joint_mask:=7 record_csv:=true`.
- [ ] Maintain `COMMISSIONING` profile (`5 deg/s`, `10 deg/s²`) and `±5 deg` envelope.
- [ ] Perform small smooth multi-joint movements; verify CSV telemetry & generate plots with `plot_commissioning_telemetry`.
- **Operator Sign-Off**: `[ ] PASS  [ ] FAIL`

### Test 11 — Controlled Communication Interruption (Watchdog Validation)
- [ ] While armed/teleoperating at low speed within ±5°, disconnect Master USB cable (or stop Master bridge node).
- [ ] Verify Slave detects watchdog timeout (~250 ms), halts trajectory progression into validated safe state (`HOLD_CURRENT_POSE`), does NOT return to HOME, and does NOT auto-restart when reconnected.
- **Operator Sign-Off**: `[ ] PASS  [ ] FAIL`

### Test 12 — Independent Hardware Emergency Stop Validation
- [ ] Mechanically support the Slave arm.
- [ ] Engage the independent hardware 5 V rail E-Stop switch during slow movement.
- [ ] Confirm servo torque cuts immediately regardless of ROS 2 state.
- [ ] Release hardware E-Stop and confirm the robot does **NOT** automatically move or re-arm.
- **Operator Sign-Off**: `[ ] PASS  [ ] FAIL`

### Test 13 — Digital Twin Read-Only Monitoring
- [ ] Verify `/physical_slave/joint_states` and `/physical_twin/telemetry` (20 Hz) reflect actual measured physical J1–J3 positions (NOT merely Master targets) and do NOT fabricate J4–J6.
- [ ] Verify existing Dashboard displays read-only telemetry without sending motion commands to hardware.
- **Operator Sign-Off**: `[ ] PASS  [ ] FAIL`
