# ESP32 A Master Firmware (GPIO 25 Potentiometer)

Reads a potentiometer on **GPIO 25** (`ADC2_CH8`) at **50 Hz** and transmits CRC16-CCITT framed
ADC samples (`$MST,<seq>,0,<raw_adc>*<CRC>\n`) to the Jetson ROS 2 orchestrator.

## Wiring (3.3 V ONLY!)
- Potentiometer outer pin 1 -> ESP32 `3.3V` (**NEVER 5V!**)
- Potentiometer outer pin 2 -> ESP32 `GND`
- Potentiometer middle wiper -> ESP32 `GPIO 25`

> **Note**: GPIO 25 uses `ADC2_CH8`, which works reliably only with Wi-Fi disabled (Wi-Fi is not used in this firmware).

## Launching Full Master-Slave Orchestration on Jetson

```bash
source /opt/ros/jazzy/setup.bash
source ~/surgisuture_ws/install/setup.bash

# Terminal 1: Launch ESP32 A Master + Jetson Teleop + ESP32 B Slave
ros2 launch surgisuture_bringup master_slave_test.launch.py \
  master_port:=/dev/ttyUSB0 slave_port:=/dev/ttyUSB1

# Terminal 2: Verify Master & Slave health
ros2 topic echo /surgisuture/hardware/esp32_master/status --once
ros2 topic echo /surgisuture/hardware/esp32_slave/status --once

# Terminal 3: Explicitly arm ESP32 B Slave (disarmed by default!)
ros2 service call /surgisuture/comm_test/set_arm_state \
  surgisuture_interfaces/srv/SetArmState "{arm: true, operator_confirmed: true}"
```
