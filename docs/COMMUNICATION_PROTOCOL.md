# SURGISUTURE AI — Serial Communication Protocol

**Status**: Single-channel bench communication test implemented in `surgisuture_hardware` (`PosixSerialTransport`, `ProtocolCodec`, `esp32_comm_test_bridge`) and `firmware/esp32_comm_test/esp32_comm_test.ino`. Multi-channel (7-axis PCA9685 + ESP32 Master potentiometers) is scheduled for Milestone 4 using the same framing and `ITransport` abstraction.

## Transport Layer
- Interface: `surgisuture::hardware::ITransport` (swappable between `PosixSerialTransport`, `MockTransport`, or future CAN/Ethernet transports without modifying control logic).
- Current bench serial settings: `115200` baud, `8N1`, raw non-blocking POSIX termios, automatic reconnection.

## Frame Format (CRC16-CCITT)
- Polynomial: `0x1021`, Initial value: `0xFFFF` (standard CRC-16/CCITT-FALSE, check `"123456789"` = `0x29B1`).
- CRC is computed over the ASCII payload strictly between `$` and `*`.

### Command Frame (`Jetson -> ESP32`)
```text
$CMD,<seq>,<arm:0|1>,<channel>,<target_us>*<CRC16_HEX>\n
```
- `seq`: Monotonically increasing `uint32` sequence number.
- `arm`: `0` = disarmed (PWM disabled), `1` = armed.
- `channel`: Servo channel index (`0` for GPIO 12 comm test).
- `target_us`: Calibrated PWM pulse width in microseconds (`[600, 2400]`).

### Acknowledgement Frame (`ESP32 -> Jetson`)
```text
$ACK,<seq>,<armed:0|1>,<watchdog:0|1>,<est_us>,<crc_errs>,<status_code>*<CRC16_HEX>\n
```
- `est_us`: Open-loop rate-limited PWM pulse currently applied on ESP32 (NOT physical encoder feedback).
- `status_code`: `0` = OK, `1` = DISARMED, `2` = WATCHDOG_SAFE, `3` = CLAMPED.

### Master Potentiometer Sample Frame (`ESP32 A Master -> Jetson`, 50 Hz)
```text
$MST,<seq>,<channel>,<raw_adc>*<CRC16_HEX>\n
```
- `channel`: Potentiometer index (`0` for GPIO 25 single-axis test).
- `raw_adc`: 12-bit ESP32 ADC reading in `[0, 4095]` (`0–3.3 V`, Wi-Fi disabled for ADC2).

## Watchdog & Fault Behavior
- ESP32 boots **DISARMED** (`duty = 0`).
- If no valid CRC16 frame arrives within `500 ms`, ESP32 immediately disables PWM output (`WATCHDOG_SAFE`).
- On the Jetson side, `esp32_comm_test_bridge` also disarms automatically on ACK timeout, serial disconnect, software E-stop, or node shutdown.
