# SURGISUTURE AI — Physical Master–Slave Serial Communication Protocol Specification (v2.0)

**Scope**: USB Serial communication between the NVIDIA Jetson Nano (ROS 2 Jazzy), **ESP32-WROOM Master** (3-DOF potentiometers), and **ESP32-WROOM Slave** (PCA9685 3-DOF PWM + MG996R analog potentiometer feedback).

## 1. Physical & Link Layer

| Parameter | Value |
|---|---|
| Transport | USB Serial (CH340/CH341 / CP2102), POSIX raw `termios` / `pyserial` |
| Baud Rate | `115200` baud (initial commissioning standard) |
| Framing | `8N1`, ASCII lines terminated by `\n` (`0x0A`), `\r` ignored |
| Integrity Check | **CRC16-CCITT-FALSE** (`poly = 0x1021`, `init = 0xFFFF`, uppercase 4-hex-digit suffix) |
| Frame Structure | `$<PAYLOAD>*<CRC16_HEX>\n` (CRC computed over `<PAYLOAD>` strictly between `$` and `*`) |
| Device Identification | Persistent `/dev/serial/by-path/` symlinks **plus** mandatory `$ID_REQ` ↔ `$HARDWARE_STATUS` role verification (`MASTER` vs `SLAVE`). Never rely solely on `/dev/ttyUSB0` vs `/dev/ttyUSB1`. |
| Parsing Policy | Non-blocking byte-stream ring buffer (`Serial.parseFloat()` is strictly forbidden). Invalid, incomplete, duplicated, or stale frames are rejected and counted. Only the latest valid target is processed (no obsolete command backlog). |

### Reference CRC16-CCITT Test Vector
- Payload `"123456789"` → CRC16 = `0x29B1`.

---

## 2. Device Identification & Heartbeat Messages (Both Boards)

### 2.1 `ID_REQ` (Jetson → ESP32)
```text
$ID_REQ,<seq>*<CRC16>\n
```
Requests an immediate `$HARDWARE_STATUS` response declaring board role (`MASTER` or `SLAVE`), firmware version, and current state.

### 2.2 `HEARTBEAT` (Bidirectional)
```text
$HEARTBEAT,<seq>,<timestamp_ms>*<CRC16>\n
```
- Sent by Jetson to Slave to keep the local 250 ms watchdog alive when no motion target is active (e.g., in `READY` or `PAUSED`).
- Echoed/acknowledged by ESP32 with local `millis()`.

---

## 3. Master ESP32 Messages (`ESP32_Master_3DOF.ino`)

### 3.1 `MASTER_STATE` (ESP32 Master → Jetson, 50 Hz)
```text
$MASTER_STATE,<seq>,<esp_us>,<d1_deg>,<d2_deg>,<d3_deg>,<mv1>,<mv2>,<mv3>,<adc1>,<adc2>,<adc3>,<cal_valid>,<sat_mask>,<flags_hex>*<CRC16>\n
```
| Field | Type | Description |
|---|---|---|
| `seq` | `uint32` | Monotonic frame sequence number |
| `esp_us` | `uint32` | ESP32 local `micros()` timestamp |
| `d1_deg..d3_deg` | `float` (2 dp) | Filtered relative Master angle `q_master[i] - q_master_home[i]` (deg) |
| `mv1..mv3` | `uint16` | Factory-calibrated ADC millivolts (`analogReadMilliVolts()`) for J1, J2, J3 |
| `adc1..adc3` | `uint16` | Raw 12-bit ADC counts `[0..4095]` |
| `cal_valid` | `0\|1` | `1` only after stationary-verified HOME capture |
| `sat_mask` | `uint8` (hex) | Bitmask of ADC rail-saturated/disconnected channels (`bit0=J1, bit1=J2, bit2=J3`) |
| `flags_hex` | `uint8` (hex) | `0x01=CAL_VALID, 0x02=SAT_WARN, 0x04=OVERRUN, 0x08=ARM_LOCKED, 0x10=CAPTURE_BUSY` |

### 3.2 Master Host Commands (Jetson → ESP32 Master)
| Message | Format | Behavior |
|---|---|---|
| Capture HOME | `$CAPTURE_HOME,<seq>*<CRC16>\n` | Starts non-blocking 500 ms stationary stability capture. **Rejected** if `ARM_LOCKED=1` or if any joint drifts > 50 mV ptp or is ADC-saturated. Saves to session & NVS. Replies `$CALIBRATION_STATUS` or `$FAULT`. |
| Calibration Status | `$CALIBRATION_STATUS,<seq>*<CRC16>\n` | Replies `$CALIBRATION_STATUS,MASTER,<cal_valid>,<z1_mv>,<z2_mv>,<z3_mv>,<dpv1>,<dpv2>,<dpv3>*<CRC16>\n` |
| Arm Lock | `$SET_ARM_LOCK,<seq>,<locked:0\|1>*<CRC16>\n` | Locks out HOME recalibration while Slave is armed or teleoperating. |
| Set Scale | `$SET_SCALE,<seq>,<joint_0_2>,<deg_per_volt>*<CRC16>\n` | Updates per-joint `degPerVolt` (disarmed only) and persists to NVS. |
| Reset Calibration | `$RESET_CAL,<seq>*<CRC16>\n` | Clears NVS HOME calibration (disarmed only). |

### 3.3 `HARDWARE_STATUS` (ESP32 Master → Jetson, 2 Hz & on `ID_REQ`)
```text
$HARDWARE_STATUS,MASTER,<fw_ver>,<seq>,<state_id>,<cal_valid>,<sat_mask>,<flags_hex>,<rate_hz>,<crc_errs>*<CRC16>\n
```

---

## 4. Slave ESP32 Messages (`ESP32_Slave_PCA9685_3DOF.ino`)

### 4.1 `SLAVE_FEEDBACK` (ESP32 Slave → Jetson, 50 Hz — Always Active, Including Passive/Disarmed)
```text
$SLAVE_FEEDBACK,<seq>,<esp_us>,<state_id>,<armed_mask>,<fault_hex>,<mv1>,<mv2>,<mv3>,<a1_meas>,<a2_meas>,<a3_meas>,<a1_set>,<a2_set>,<a3_set>,<pwm1_us>,<pwm2_us>,<pwm3_us>,<vel1>,<vel2>,<vel3>,<cal_mask>*<CRC16>\n
```
| Field | Type | Description |
|---|---|---|
| `seq` | `uint32` | Monotonic Slave telemetry sequence number |
| `esp_us` | `uint32` | ESP32 Slave local `micros()` |
| `state_id` | `uint8` (`0..12`) | Safety FSM state (see Section 5) |
| `armed_mask` | `uint8` (`0..7`) | Bitmask of currently PWM-enabled joints (`bit0=J1, bit1=J2, bit2=J3`) |
| `fault_hex` | `uint16` (hex) | Active fault bitmask (see Section 6) |
| `mv1..mv3` | `uint16` | Actual analog feedback millivolts (`GPIO26`, `GPIO25`, `GPIO33`) |
| `a1_meas..a3_meas` | `float` (2 dp) | Calibrated measured servo shaft angle (deg), `NaN` if feedback invalid |
| `a1_set..a3_set` | `float` (2 dp) | Current velocity/accel-limited ramped setpoint (deg) |
| `pwm1_us..pwm3_us` | `uint16` | Applied PWM pulse width (µs); `0` when channel is inhibited/disarmed |
| `vel1..vel3` | `float` (2 dp) | Estimated actual physical servo velocity from feedback (deg/s) |
| `cal_mask` | `uint8` (`0..7`) | Bitmask of joints with `calibration_validated == true` |

### 4.2 `SLAVE_COMMAND` (Jetson → ESP32 Slave, 50 Hz during Motion/Teleop)
```text
$SLAVE_COMMAND,<seq>,<active_mask>,<t1_deg>,<t2_deg>,<t3_deg>,<profile_id>,<control_mode>*<CRC16>\n
```
- `seq`: Strictly increasing sequence number (duplicates or older sequences rejected).
- `active_mask`: Bitmask (`0..7`) of joints authorized to track targets; masked-off joints hold their current safe setpoint.
- `t1_deg..t3_deg`: Requested target **servo shaft angles in degrees**. Enforced against both mechanical limits and commissioning envelope around `q_slave_home`.
- `profile_id`: `0=ULTRA_SLOW (2 deg/s, 5 deg/s²)`, `1=COMMISSIONING (5 deg/s, 10 deg/s²)`, `2=SLOW (10 deg/s, 20 deg/s²)`, `3=NORMAL_TEST (15 deg/s, 25 deg/s²)`.
- `control_mode`: `0=POSITION_WITH_FEEDBACK` (default), `1=EXTERNAL_PID_EXPERIMENTAL` (rejected unless explicitly unlocked).

### 4.3 Slave Commissioning & Safety Commands (Jetson → ESP32 Slave)
| Message | Format | Description |
|---|---|---|
| Hardware Check | `$HW_CHECK,<seq>*<CRC16>\n` | Runs I2C bus scan (confirms `0x40` PCA9685), ADC rail check, OE/ESTOP check. Zero PWM enabled. |
| Read Current Pose | `$READ_POSE,<seq>*<CRC16>\n` | Stage 3: Acquires 40 stationary samples (800 ms, non-blocking) with PWM inhibited. Computes mean, median, stddev (V), estimated angles, and validity. Emits `$POSE_REPORT`. |
| Capture Slave HOME | `$CAPTURE_SLAVE_HOME,<seq>*<CRC16>\n` | Stage 4: Latches validated Stage 3 pose into session `q_slave_home`, initializes targets/ramps/PID to current measured pose, transitions to `WAIT_FOR_ARMING`. Never writes NVS. |
| Arm Request | `$ARM_REQUEST,<seq>,<joint_mask>,<operator_confirmed:0\|1>*<CRC16>\n` | Stage 6→7: Performs **bumpless enable** (preloads PWM count matching measured pose before enabling masked channels). Requires `operator_confirmed=1`, valid HOME, valid feedback, PCA9685 OK, no faults. |
| Enable Teleop | `$ENABLE_TELEOP,<seq>,<enable:0\|1>*<CRC16>\n` | Stage 8: Transitions `READY` ↔ `TELEOPERATION` (or `PAUSED`). |
| Disarm Request | `$DISARM_REQUEST,<seq>*<CRC16>\n` | Immediately inhibits all PCA9685 channels (`ALL_LED_OFF` FULL-OFF + OE HIGH if wired) → `DISARMED`. |
| Software E-Stop | `$ESTOP,<seq>,<engage:0\|1>*<CRC16>\n` | Latches `ESTOP` and inhibits PWM; releasing transitions only to `DISARMED`. |
| Clear Fault | `$FAULT_CLEAR,<seq>*<CRC16>\n` | Explicit operator fault reset → `DISARMED`. |
| Set Profile | `$SET_PROFILE,<seq>,<profile_id>*<CRC16>\n` | Explicit operator speed profile selection (only while `DISARMED`, `READY`, or `PAUSED`). |
| Set Envelope | `$SET_ENVELOPE,<seq>,<j_idx>,<half_deg>*<CRC16>\n` | Sets commissioning envelope `[home - half_deg, home + half_deg]` (default `5.0 deg`). |
| Set Watchdog | `$SET_WATCHDOG,<seq>,<timeout_ms>,<action:0=HOLD\|1=INHIBIT>*<CRC16>\n` | Configures local ESP32 watchdog timeout (default `250 ms`) and comm-loss safe action. |
| Set Calibration | `$SET_CAL_PROFILE,<seq>,<j>,<v0>,<v180>,<pwm0>,<pwm180>,<mmin>,<mmax>,<dir>,<valid>*<CRC16>\n` | Updates per-joint runtime calibration (disarmed only). |
| Save Cal to NVS | `$SAVE_CAL_NVS,<seq>*<CRC16>\n` | Explicit operator persistence of permanent servo calibration to NVS (never automatic). |
| Calibration Status | `$CALIBRATION_STATUS,<seq>*<CRC16>\n` | Queries current calibration profiles & session HOME. |

### 4.4 Slave Status, Pose Report & Fault Frames (ESP32 Slave → Jetson)
- **`HARDWARE_STATUS`** (2 Hz & on `ID_REQ`/`HW_CHECK`):
  ```text
  $HARDWARE_STATUS,SLAVE,<fw_ver>,<seq>,<state_id>,<i2c_addr_hex>,<pca_ok>,<armed_mask>,<fault_hex>,<estop>,<crc_errs>,<watchdog_ms>,<profile_id>*<CRC16>\n
  ```
- **`POSE_REPORT`** (after `$READ_POSE`):
  ```text
  $POSE_REPORT,<seq>,<valid:0|1>,<mean1_v>,<med1_v>,<std1_v>,<ang1_deg>,<mean2_v>,<med2_v>,<std2_v>,<ang2_deg>,<mean3_v>,<med3_v>,<std3_v>,<ang3_deg>*<CRC16>\n
  ```
- **`CALIBRATION_STATUS`** (on query / update):
  ```text
  $CALIBRATION_STATUS,SLAVE,<cal_mask>,<home_valid>,<h1_deg>,<h2_deg>,<h3_deg>,<env1>,<env2>,<env3>,<v0_1>,<v180_1>,<v0_2>,<v180_2>,<v0_3>,<v180_3>*<CRC16>\n
  ```
- **`FAULT`** (immediate async event):
  ```text
  $FAULT,<seq>,<fault_hex>,<state_id>,<reason_code>*<CRC16>\n
  ```

---

## 5. Safety State IDs (Shared Across Firmware & ROS 2)

| ID | State Name | PWM State |
|---|---|---|
| `0` | `BOOT` | Inhibited |
| `1` | `HARDWARE_CHECK` | Inhibited |
| `2` | `DISARMED` | Inhibited |
| `3` | `READ_CURRENT_POSE` | Inhibited |
| `4` | `CALIBRATION` | Inhibited |
| `5` | `HOME_CAPTURED` | Inhibited |
| `6` | `WAIT_FOR_ARMING` | Inhibited |
| `7` | `ARMING` | Bumpless preload on masked joints |
| `8` | `READY` | Holding captured/current pose |
| `9` | `TELEOPERATION` | Velocity/accel-limited tracking |
| `10` | `PAUSED` | Holding current setpoint |
| `11` | `FAULT` | Safe state (inhibited or hold-on-comm-loss) |
| `12` | `ESTOP` | Inhibited (latched) |

## 6. Fault Bitmask (`fault_hex`)

| Bit | Mask | Fault Condition |
|---|---|---|
| 0 | `0x0001` | PCA9685 I2C missing or communication failure |
| 1 | `0x0002` | J1 feedback ADC invalid / saturated / open |
| 2 | `0x0004` | J2 feedback ADC invalid / saturated / open |
| 3 | `0x0008` | J3 feedback ADC invalid / saturated / open |
| 4 | `0x0010` | Local command watchdog timeout (> 250 ms) |
| 5 | `0x0020` | Tracking error exceeded threshold |
| 6 | `0x0040` | Measured velocity runaway exceeded threshold |
| 7 | `0x0080` | Bumpless enable unexpected jump detected |
| 8 | `0x0100` | Software or hardware E-Stop active |
| 9 | `0x0200` | Unstable pose measurement during Stage 3 |
| 10 | `0x0400` | Mechanical / commissioning limit violation |
| 11 | `0x0800` | Serial CRC / framing fault threshold |
