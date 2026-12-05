# ESP32 Communication Test Firmware (GPIO 12)

Isolated bench test firmware to validate **ROS 2 (`surgisuture_hardware`) ↔ ESP32 USB Serial**
communication on **1 servomotor connected to GPIO 12**, using the SURGISUTURE AI CRC16-CCITT protocol.

## Wiring & Electrical Safety

- **Servo Signal**: ESP32 `GPIO 12`
- **Servo Power (`+5V` to `+6V`)**: **Independent external DC power supply** through a physical Emergency Stop switch. **NEVER** power an MG996R from the ESP32 3.3V or USB 5V pin.
- **Common Ground**: Connect External PSU `GND` to ESP32 `GND`.
- **ESP32 GPIO 12 Boot Warning**: GPIO 12 (`MTDI`) is a boot strapping pin on classic ESP32 boards. If the servo pulls GPIO 12 HIGH during reset, the ESP32 selects 1.8V flash voltage and fails to boot. If flashing or booting fails, unplug the GPIO 12 signal wire during reset/flash.

## Flashing

- **Arduino IDE**: Open `esp32_comm_test.ino`, select board `ESP32 Dev Module`, baud `115200`, and upload (zero external libraries required; uses native ESP32 LEDC PWM).
- **PlatformIO**: `pio run -t upload` from this directory.

## Running the ROS 2 Test on Jetson

```bash
source /opt/ros/jazzy/setup.bash
source ~/surgisuture_ws/install/setup.bash

# Terminal 1: launch isolated communication test bridge
ros2 launch surgisuture_bringup esp32_comm_test.launch.py serial_port:=/dev/ttyUSB0

# Terminal 2: monitor hardware status and feedback (disarmed by default)
ros2 topic echo /surgisuture/hardware/esp32_slave/status

# Terminal 3: explicitly arm the servo (operator confirmation required)
ros2 service call /surgisuture/comm_test/set_arm_state \
  surgisuture_interfaces/srv/SetArmState "{arm: true, operator_confirmed: true}"

# Move servo (radians within [-1.57, +1.57])
ros2 topic pub --once /surgisuture/comm_test/target_angle std_msgs/msg/Float64 "{data: 0.5}"
ros2 topic pub --once /surgisuture/comm_test/target_angle std_msgs/msg/Float64 "{data: -0.5}"
ros2 topic pub --once /surgisuture/comm_test/target_angle std_msgs/msg/Float64 "{data: 0.0}"

# Disarm or trigger software E-stop
ros2 service call /surgisuture/comm_test/set_arm_state \
  surgisuture_interfaces/srv/SetArmState "{arm: false, operator_confirmed: true}"
```
