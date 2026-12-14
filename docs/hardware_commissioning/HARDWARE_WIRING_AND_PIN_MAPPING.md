# SURGISUTURE AI — Hardware Wiring & Pin Mapping (Physical 3-DOF Commissioning)

**Active Scope**: Strictly **J1, J2, J3**. J4, J5, J6 and the surgical gripper MUST remain inactive and disconnected/unpowered during commissioning.

---

## 1. USB Serial Mapping (NVIDIA Jetson Nano)

Because both ESP32 boards use CH340/CH341 USB-to-Serial bridges without unique USB serial numbers, `/dev/serial/by-id/` collides. Always identify boards using **persistent USB port paths** AND the firmware's explicit `$ID_REQ` ↔ `$HARDWARE_STATUS` role verification:

| Role | Current Device | Persistent Physical USB Path (Observed on Jetson) | Firmware Role ID |
|---|---|---|---|
| **ESP32 Master** | `/dev/ttyUSB0` | `/dev/serial/by-path/platform-3610000.usb-usb-0:2.4:1.0-port0` | `MASTER` (`M3DOF_2.0.0`) |
| **ESP32 Slave** | `/dev/ttyUSB1` | `/dev/serial/by-path/platform-3610000.usb-usb-0:2.3:1.0-port0` | `SLAVE` (`S3DOF_2.0.0`) |

---

## 2. ESP32-WROOM Master Pin Mapping (Preserved)

| Joint | Function | ESP32 Master GPIO | ADC Channel | Notes |
|---|---|---|---|---|
| **J1** | Base yaw potentiometer | `GPIO34` | `ADC1_CH6` | Input-only, 12-bit, 11 dB (`0–3.3 V`) |
| **J2** | Shoulder pitch potentiometer | `GPIO35` | `ADC1_CH7` | Input-only, 12-bit, 11 dB (`0–3.3 V`) |
| **J3** | Elbow pitch potentiometer | `GPIO32` | `ADC1_CH4` | 12-bit, 11 dB (`0–3.3 V`) |
| J4–J6 | Inactive | — | — | Not sampled in `ESP32_Master_3DOF.ino` |

- Power potentiometers strictly from **ESP32 3.3 V** and **GND** — NEVER apply 5 V to ESP32 ADC pins.

---

## 3. ESP32-WROOM Slave Pin Mapping (Operator-Verified Actual Wiring)

> [!IMPORTANT]
> The original specification proposed GPIO36 / GPIO39 / GPIO34 for Slave analog feedback, subject to physical wiring verification. The operator confirmed the actual assembled Slave feedback wiring uses **GPIO26 (J1)**, **GPIO25 (J2)**, and **GPIO33 (J3)**. `ESP32_Slave_PCA9685_3DOF.ino` and `joint_calibration.yaml` are configured to match this exact physical wiring.

| Joint | Mechanical Role | PCA9685 Channel | Feedback ADC GPIO | ESP32 ADC Channel | Critical Hardware Note |
|---|---|---|---|---|---|
| **J1** | Base yaw | `CH0` | **`GPIO26`** | `ADC2_CH9` | **Wi-Fi & Bluetooth MUST stay OFF** (`btStop()`) for ADC2 accuracy! |
| **J2** | Shoulder pitch | `CH1` | **`GPIO25`** | `ADC2_CH8` | **Wi-Fi & Bluetooth MUST stay OFF** (`btStop()`) for ADC2 accuracy! Gravity-loaded! |
| **J3** | Elbow pitch | `CH2` | **`GPIO33`** | `ADC1_CH5` | ADC1 channel; check upper joint cable slack. |
| J4–J6, Gripper | Inactive | `CH3..CH15` | — | — | Permanently forced `FULL-OFF` (`OFF_H = 0x10`) in firmware. |

### Analog Feedback Electrical Protection Check
Before powering servos while connected to ESP32 ADC pins:
1. Measure each MG996R internal potentiometer wiper voltage with a multimeter across its accessible travel — verify it stays strictly within **`0.25 V – 3.05 V`** (and never exceeds `3.3 V` during 5 V rail power-up transients!).
2. Use a series protection resistor (e.g., `1 kΩ – 4.7 kΩ`) on each feedback line to protect ESP32 ADC ESD diodes and prevent loading the servo's internal potentiometer bridge.
3. Verify the feedback tap does not disturb the servo's internal closed-loop stability.

---

## 4. PCA9685 & Power Distribution Wiring

| Signal | From | To | Requirement |
|---|---|---|---|
| I2C Data | Slave ESP32 `GPIO21` | PCA9685 `SDA` | 100 kHz I2C for noise immunity |
| I2C Clock | Slave ESP32 `GPIO22` | PCA9685 `SCL` | Expected I2C address `0x40` (verified via I2C probe) |
| Logic Power | Slave ESP32 `3V3` | PCA9685 `VCC` | 3.3 V logic level matching ESP32 I2C |
| Logic Ground | Slave ESP32 `GND` | PCA9685 `GND` | Common reference |
| Servo Power | **S-100-5 (+5 V / 20 A)** → **Fuse** → **Hardware E-Stop** | PCA9685 `V+` | Strictly separate from ESP32 USB/3.3 V rail! |
| Common Ground | S-100-5 `GND` | PCA9685 `GND` & Slave ESP32 `GND` | Star-point common ground mandatory |

### PCA9685 `OE` (Output Enable) Safety Policy
- PCA9685 `OE` is **active-LOW** (`LOW` = outputs enabled, `HIGH` = outputs high-impedance disabled).
- Many breakout boards tie `OE` to `GND` via a 10 kΩ pull-down resistor — **DO NOT assume an unconnected `OE` pin is safely disabled!**
- Firmware Layer 1 protection: `ESP32_Slave_PCA9685_3DOF.ino` writes `ALL_LED_OFF_H = 0x10` (**FULL-OFF** across all 16 channels) before waking the oscillator on boot and on any disarm/fault/E-stop.
- Hardware Layer 2 protection (Recommended): Wire `OE` through a `10 kΩ` pull-up to `3.3 V` and drive it from a dedicated Slave GPIO (set `kPcaOePin` in firmware) so outputs stay high-Z during ESP32 reset/brownout.
- Hardware Layer 3 protection (**Mandatory**): Keep the independent **Hardware E-Stop switch** in series with the S-100-5 `+5 V` servo supply rail, rated for full stall current (> 10 A for 3× MG996R) behind a properly rated protection fuse.
