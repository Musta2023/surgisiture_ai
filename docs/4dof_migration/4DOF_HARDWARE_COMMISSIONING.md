# SURGISUTURE AI — 4-DOF Physical Hardware Commissioning Guide

- **Document ID**: `4DOF_HARDWARE_COMMISSIONING.md`
- **Project**: SURGISUTURE AI
- **Responsible Engineer**: Mustapha Laaraj
- **Firmware Targets**:
  - Master ESP32: `firmware/ESP32_Master_4DOF/ESP32_Master_4DOF.ino` (`M4DOF_2.0.0`, flashed & HOME captured on `/dev/ttyUSB0`)
  - Slave ESP32: `firmware/ESP32_Slave_PCA9685_4DOF/ESP32_Slave_PCA9685_4DOF.ino` (`S4DOF_2.0.0`, compile-verified `380,549 B / 29%` flash; **NOT auto-flashed**; legacy `ESP32_Slave_PCA9685_3DOF.ino` preserved untouched)
- **Configuration Files**:
  - [`src/surgisuture_bringup/config/robot_config.yaml`](../../src/surgisuture_bringup/config/robot_config.yaml)
  - [`src/surgisuture_bringup/config/joint_calibration.yaml`](../../src/surgisuture_bringup/config/joint_calibration.yaml)
  - [`src/surgisuture_bringup/config/hardware_commissioning.yaml`](../../src/surgisuture_bringup/config/hardware_commissioning.yaml)

---

## 1. Operator-Verified Hardware Wiring Tables

### 1.1 Master ESP32-WROOM (`/dev/ttyUSB0`, Wi-Fi & Bluetooth OFF)

| Logical Joint | URDF Name | ESP32 GPIO | ADC Channel | Status (2026-12-16) |
|---|---|---|---|---|
| **J1** | `joint_1` | **GPIO34** | `ADC1_CH6` | Verified; perpendicular HOME captured (`1139 mV`) |
| **J2** | `joint_2` | **GPIO35** | `ADC1_CH7` | Verified; perpendicular HOME captured (`2858 mV` — note `~21°` margin to `3120 mV` ceiling) |
| **J3** | `joint_3` | **GPIO32** | `ADC1_CH4` | Verified; perpendicular HOME captured (`1494 mV`) |
| **J6** | `joint_6` | **GPIO25** | `ADC2_CH8` (Wi-Fi/BT OFF via `btStop()`) | Verified; perpendicular HOME captured (`1544 mV`) |
| *J4 / J5* | *Removed* | *Disabled* | — | Permanently removed from Master acquisition |

### 1.2 Slave ESP32-WROOM (`/dev/ttyUSB1`) + PCA9685 (`I2C 0x40`, `SDA=21`, `SCL=22`, `50 Hz`)

Power supply: **S-100-5 (`+5 V / 20 A`)** wired to PCA9685 `V+` with star-point common GND (`S-100-5 ↔ PCA9685 ↔ ESP32 Slave`) and an independent hardware E-stop switch on the `+5 V` rail.

| Actuator | URDF Name | PCA9685 Channel | Feedback ADC GPIO | ADC Channel | Gear Ratio | Commissioning Status |
|---|---|---|---|---|---|---|
| **J1** | `joint_1` | **CH0** | **GPIO26** | `ADC2_CH9` (Wi-Fi/BT OFF) | `1:1` direct | 37-pt cal validated (`R²=0.99943`) |
| **J2** | `joint_2` | **CH1** | **GPIO25** | `ADC2_CH8` (Wi-Fi/BT OFF) | `4:1` planetary (20T/60T) | Gravity-loaded (`HOLD_CURRENT_POSE`) |
| **J3** | `joint_3` | **CH2** | **GPIO33** | `ADC1_CH5` | `7:1` planetary (12T/72T) | Gravity-loaded (`HOLD_CURRENT_POSE`) |
| **J6** | `joint_6` | **CH3** | **GPIO32** | `ADC1_CH4` | **`null` (UNCONFIRMED)** | **HARD-LOCKED** (`ARM_REJECTED_J6_NOT_COMMISSIONED`) |
| **Gripper** | `gripper_*` | **CH4** | **NONE** | No physical sensor | Crank-slider (open-loop) | **DISABLED BY DEFAULT** (no fabricated feedback!) |
| *Unused* | — | **CH5..CH15** | — | — | — | Permanently forced **FULL-OFF** (`0x1000`) |

---

## 2. Preserved Real-Time Control & Safety Invariants

- **Zero-Motion Startup**: On boot/reset/reconnect, all 16 PCA9685 channels are forced FULL-OFF; firmware never sends `0°` or `90°` at startup.
- **500 Hz Quiet-Valley Filtering**: Preserved identically (`AnalogFeedbackFilter.h`) to reject MG996R H-bridge ground-bounce spikes without slowing the 50 Hz control loop.
- **3rd-Order Jerk-Limited S-Curve**: Preserved identically in `stepJointMotionControl()`.
- **Gravity-Safe Handling of J2 & J3**: Default watchdog/pause/stop strategy is `WD_HOLD_CURRENT_POSE` (freezing the ramped setpoint while holding position). Cutting PWM (`WD_INHIBIT_PWM`) must only be used when the arm is mechanically supported or during an emergency stop.
- **Single Gearbox Application**: `slave_joint_target = slave_home + dir * gain * master_delta`, then `servo_target = servo_home + tdir * R * (slave_joint_target - slave_home)`, and `q_meas = q_home + tdir * (theta_meas - theta_home) / R`.
- **J6 Transmission Lock**: `robot_config.yaml`, `joint_calibration.yaml`, `physical_teleop_mapper.py`, and `ESP32_Slave_PCA9685_4DOF.ino` ALL independently block physical J6 activation until the J6 reduction ratio is explicitly confirmed and J6's independent calibration is saved to NVS (`surgi_s4_cal`).

---

## 3. Proposed Conservative J6 Commissioning Parameters

> [!WARNING]
> The values below are **proposed initial commissioning limits**, NOT physically validated hardware specifications. Do NOT reuse J1, J2, or J3 calibration coefficients for J6.

```yaml
j6_commissioning:
  enabled: false
  transmission_ratio_confirmed: false
  pca9685_channel: 3
  feedback_adc_gpio: 32
  max_shaft_velocity_deg_s: 2.0
  max_shaft_acceleration_deg_s2: 5.0
  max_shaft_jerk_deg_s3: 10.0
  initial_test_amplitude_deg: 2.0
```

---

## 4. Progressive 10-Step Physical Commissioning Procedure

> [!CAUTION]
> Every step that enables servo power requires explicit operator supervision and hand-on-E-stop readiness. Never skip ahead or automatically arm the robot.

1. **Bench Pre-Check (Hardware Wiring Fix Needed Before Step 2)**:
   - Prior bench telemetry on `2026-12-16` with `S-100-5` ON showed elevated ripple on J1 (`177 mV ptp` vs `20 mV` Dec 14 baseline) and pinned ADC voltages on J2 (`3.126 V`) and J3 (`2.946–3.050 V`), safely tripping `FAULT (PWM=0)`.
   - **Action**: Verify star-point common GND (`S-100-5 GND ↔ PCA9685 GND ↔ ESP32 Slave GND`) and J2/J3 feedback continuity with a multimeter before re-energizing servos.
2. **Passive Hardware Telemetry (Zero Motion)**:
   - Flash `ESP32_Slave_PCA9685_4DOF.ino` ONLY after operator confirmation, then launch `physical_hardware_passive.launch.py`.
   - Confirm `$HARDWARE_STATUS,SLAVE,S4DOF_2.0.0`, PCA9685 `0x40` OK, and stable `0.25–3.05 V` readings (`std < 25 mV`) on all 4 feedback channels (`GPIO26, 25, 33, 32`).
3. **J1, J2, J3 Regression Verification**:
   - Verify J1 (`1:1`), J2 (`4:1`), and J3 (`7:1`) track smoothly in `ULTRA_SLOW` (`2 deg/s`) and `COMMISSIONING` (`5 deg/s`) with RViz / Dashboard matching physical motion.
4. **Passive J6 Analog Feedback Check (Actuator Inhibited)**:
   - Manually rotate J6 by hand while disarmed and verify monotonic, low-noise voltage on `GPIO32` (`SLAVE_FEEDBACK` index 3). Confirm physical J6 mechanical gear ratio and update `robot_config.yaml` and `joint_calibration.yaml`.
5. **Independent J6 PWM & Limit Characterization (`CAL_PWM`)**:
   - Perform small-step raw `CAL_PWM` sweep on `CH3` with operator supervision to measure J6's own `vAt0Deg`, `vAt180Deg`, `pwmAt0Us`, `pwmAt180Us`, direction, and safe `[mechMinDeg, mechMaxDeg]`. Save via `SET_CAL_PROFILE` + `SAVE_CAL_NVS`.
6. **Supervised Small-Amplitude J6 Motion (`±2.0°`)**:
   - Launch `physical_4dof_j6_commissioning.launch.py`, unlock J6 via `UNLOCK_J6_COMMISSIONING,<seq>,<ratio>,1`, arm `mask=8` (J6 only), and execute `±2.0°` single-joint step tests at `2.0 deg/s`, `5.0 deg/s²`, `10.0 deg/s³`.
7. **J6 S-Curve Tracking Validation**:
   - Inspect CSV telemetry (`tracking_error_deg`, velocity, acceleration, jerk) and confirm smooth C2 convergence with zero overshoot.
8. **Independent Gripper Open/Close Test (`CH4`)**:
   - With arm disarmed/stationary, test open-loop `GRIPPER_PWM` on `CH4` to find exact closed/open PWM endpoints (`600..2400 us`) without exceeding mechanical jaw stops.
9. **Coordinated 4-DOF Master–Slave Teleoperation**:
   - Engage Master–Slave teleoperation on `J1, J2, J3, J6` (`arm_joint_mask=15`) starting in `ULTRA_SLOW` with bumpless physical HOME capture.
10. **Fault Injection & E-Stop Verification**:
    - Validate stale feedback (`ADC_J6`), USB disconnect watchdog (`HOLD_CURRENT_POSE` for J2/J3), remote Dashboard `POST /stop`, and physical hardware E-stop. Confirm zero automatic resumption after E-stop release.
