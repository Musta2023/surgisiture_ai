# SURGISUTURE AI — Current Physical Pose Initialization & HOME Capture Procedure

This document defines the mandatory **Zero-Motion Startup Sequence (Stages 1–8)** that preserves the current physical configuration of the partially assembled Slave arm without ever commanding an arbitrary 0°, 90°, or URDF HOME pose.

---

## 1. Fundamental Principles

1. **Photograph Reference ≠ Known Angles**: The current mechanical configuration (blue circular base, yellow cylindrical assembly, yellow joint housing, nearly vertical blue upper arm, upper joint housing) must be preserved during boot. Exact servo shaft angles are NEVER inferred from the photograph — they are measured via calibrated analog feedback.
2. **Volatile Session HOME vs Permanent Calibration**:
   - **Session HOME** (`q_slave_home`): Captured in RAM each session from the robot's current stationary physical pose (Stage 4). Never overwrites NVS.
   - **Permanent Servo Calibration** (`vAt0Deg`, `vAt180Deg`, `pwmAt0Us`, `pwmAt180Us`, `mechMinDeg`, `mechMaxDeg`, `direction`, `calValid`): Stored independently per servo in `joint_calibration.yaml` and ESP32 NVS (`surgi_s3_cal`), updated ONLY on explicit operator command (`SAVE_CAL_NVS`).
3. **Zero Double HOME Subtraction**:
   - `ESP32_Master_3DOF.ino` outputs relative Master deltas `delta_q_master[i] = q_master[i] - q_master_home[i]`.
   - `physical_teleop_mapper.py` applies:
     `q_slave_target[i] = q_slave_home[i] + direction[i] * scale[i] * delta_q_master[i]`.
   - Immediately after Stage 4 and Stage 5, `delta_q_master = [0, 0, 0]`, so `q_slave_target == q_slave_home == current physical Slave pose`.

---

## 2. Step-by-Step Zero-Motion Initialization Sequence

### Stage 1 — `BOOT` (Automatic on Power-Up / Reset)
- Verify the Slave arm is **mechanically supported** and base is firmly clamped.
- Connect Master ESP32 (`USB0`) and Slave ESP32 (`USB1`).
- Slave ESP32 boots with `btStop()`, sets `ALL_LED_OFF_H = 0x10` (FULL-OFF on CH0..CH15), configures PCA9685 to 50 Hz, and enters `HARDWARE_CHECK` → `DISARMED`. **Zero PWM pulses are generated.**

### Stage 2 — `HARDWARE_CHECK`
Launch the passive stack:
```bash
ros2 launch surgisuture_bringup physical_hardware_passive.launch.py
```
Run hardware check via the interactive tool (`ros2 run surgisuture_teleop joint_calibration_tool`, option `[2]`) or service:
```bash
ros2 service call /physical_slave/hardware_check std_srvs/srv/Trigger
```
Verify:
- PCA9685 responds at `0x40`.
- Master & Slave roles verified (`MASTER` on USB0, `SLAVE` on USB1).
- All three feedback voltages (`GPIO26`, `GPIO25`, `GPIO33`) are inside the valid non-saturated electrical window (`0.250 V – 3.050 V`) while servos are powered (with PWM inhibited) or feedback circuits powered.
- Zero active faults; hardware E-stop tested and accessible.

### Stage 3 — `READ_CURRENT_SLAVE_POSE` (Passive, PWM Inhibited)
Keep the Slave arm completely stationary and call option `[3]` in `joint_calibration_tool` (or `/physical_slave/read_current_pose`):
- Acquires 40 samples over 800 ms at 50 Hz while PWM stays **FULL-OFF**.
- Computes **mean voltage**, **median voltage**, **standard deviation (V)**, and **estimated servo angle (deg)** per joint.
- Rejects any channel with saturated/invalid voltage or `std_v > 0.025 V` (transitions to `FAULT` rather than clamping invalid readings).
- Record the reported voltages and angles in the commissioning log.

### Stage 4 — `CAPTURE_SLAVE_HOME`
Call option `[4]` in `joint_calibration_tool` (or `/physical_slave/capture_home`):
- Latches the validated Stage 3 measured pose into session `q_slave_home = [q1_initial, q2_initial, q3_initial]`.
- Initializes `requestedTargetDeg`, `rampedSetpointDeg`, `prevMeasFiltDeg`, zeroes commanded velocities, and resets all external PID integrators/derivatives.
- Transitions `HOME_CAPTURED` → `WAIT_FOR_ARMING`. **PWM remains strictly inhibited.**

### Stage 5 — `CAPTURE_MASTER_HOME`
Place the physical Master arm in its comfortable neutral reference posture (matching your intended operator neutral pose) and hold it stationary. Call option `[5]` in `joint_calibration_tool` (or `/physical_master/capture_home`):
- Master ESP32 runs a non-blocking 500 ms stability window (25 samples @ 50 Hz).
- Rejects capture if any potentiometer drifts > 50 mV peak-to-peak or sits at an ADC saturation rail.
- Saves `q_master_home` and immediately outputs `rel_deg = [0.00, 0.00, 0.00]`.

### Stage 6 — `WAIT_FOR_ARMING`
Inspect the passive snapshot (option `[1]`):
- Confirm Slave `servo_meas_deg` matches `slave_home_deg`.
- Confirm Master `rel_deg` is within `±2.0 deg` of `0.0`.
- Confirm proposed initial PWM values correspond to the actual physical servo angles (never assume voltage-to-angle alone guarantees exact PWM match — verify on one mechanically supported joint at a time!).

### Stage 7 — `BUMPLESS_ENABLE` (`ARMING` → `READY`)
- Test **one mechanically supported joint at a time** (`arm_joint_mask = 1` for J1, `2` for J2, `4` for J3).
- Preloads the exact calibrated PWM count matching `measAngleFiltDeg` to that single PCA9685 channel while keeping all other channels FULL-OFF.
- Monitors analog feedback for 200 ms: if an unexpected jump `> 4.0 deg` occurs, firmware **immediately inhibits PWM** and latches `FAULT_BUMPLESS_JUMP` so the operator can investigate angle-to-PWM calibration before proceeding.
- Note: Software bumpless preloading minimizes startup jump, but zero physical displacement on initial power-up cannot be guaranteed by software alone due to servo deadband, internal controller offset, gear backlash, and gravity torque. Always mechanically support the arm!

### Stage 8 — `TELEOPERATION`
- Only after individual single-joint tests (Tests 6, 7, 8) pass cleanly, authorize `COMMISSIONING` mode (`5 deg/s`, `10 deg/s²`, `±5 deg` envelope, External PID OFF) and enable relative Master–Slave tracking one joint at a time (Test 9), then all 3 joints together (Test 10).
