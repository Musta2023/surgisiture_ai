# SURGISUTURE AI — Build, Flash & Launch Guide (Physical 3-DOF Integration)

## 1. Build ROS 2 Jazzy Workspace

```bash
cd /home/team/surgisuture_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-select surgisuture_teleop surgisuture_bringup
source install/setup.bash
```

Run software unit tests (pure software, zero hardware access):
```bash
pytest /home/team/surgisuture_ws/src/surgisuture_teleop/test/test_physical_commissioning.py -v
```

---

## 2. Compile & Flash ESP32 Firmwares (`arduino-cli`)

> [!WARNING]
> **SAFETY BEFORE FLASHING SLAVE (`/dev/ttyUSB1`)**: Disconnect or switch OFF the external **S-100-5 (+5 V) servo power supply** (engage the hardware E-Stop) before flashing the Slave ESP32 so no legacy firmware or boot glitch can energize servos!

### Compile Only (Verify Build)
```bash
arduino-cli compile --fqbn esp32:esp32:esp32 /home/team/surgisuture_ws/firmware/ESP32_Master_3DOF
arduino-cli compile --fqbn esp32:esp32:esp32 /home/team/surgisuture_ws/firmware/ESP32_Slave_PCA9685_3DOF
```

### Flash ESP32 Master (`/dev/ttyUSB0`)
```bash
arduino-cli upload -p /dev/ttyUSB0 --fqbn esp32:esp32:esp32 /home/team/surgisuture_ws/firmware/ESP32_Master_3DOF
```

### Flash ESP32 Slave (`/dev/ttyUSB1` — with 5 V Servo Power OFF!)
```bash
arduino-cli upload -p /dev/ttyUSB1 --fqbn esp32:esp32:esp32 /home/team/surgisuture_ws/firmware/ESP32_Slave_PCA9685_3DOF
```

---

## 3. Progressive Launch Commands

### Step A — Passive Inspection & HOME Capture Only (Tests 1–4, Zero Motion Possible)
Terminal 1:
```bash
source /opt/ros/jazzy/setup.bash
source /home/team/surgisuture_ws/install/setup.bash
ros2 launch surgisuture_bringup physical_hardware_passive.launch.py
```

Terminal 2 (Interactive Calibration & Commissioning Tool):
```bash
source /opt/ros/jazzy/setup.bash
source /home/team/surgisuture_ws/install/setup.bash
ros2 run surgisuture_teleop joint_calibration_tool
```

### Step B — Single-Joint Commissioning (Tests 5–9)
Start with **J1 only** (`arm_joint_mask:=1`), then **J2 only** (`arm_joint_mask:=2`), then **J3 only** (`arm_joint_mask:=4`):
```bash
ros2 launch surgisuture_bringup physical_master_slave_3dof.launch.py arm_joint_mask:=1 record_csv:=true
```

### Step C — Three-Joint Synchronized Teleoperation (Test 10 — ONLY after Tests 1–9 PASS)
```bash
ros2 launch surgisuture_bringup physical_master_slave_3dof.launch.py arm_joint_mask:=7 record_csv:=true
```

Explicit operator sequence in a second terminal:
```bash
# Stage 2: Hardware check (PCA9685 0x40 + ADC)
ros2 service call /commissioning/hardware_check std_srvs/srv/Trigger

# Stage 3: Passive stationary pose read (PWM inhibited)
ros2 service call /commissioning/read_slave_pose std_srvs/srv/Trigger

# Stage 4: Capture current physical Slave pose as session HOME
ros2 service call /commissioning/capture_slave_home std_srvs/srv/Trigger

# Stage 5: Capture Master neutral HOME (keep Master still for 1 s)
ros2 service call /physical_master/capture_home std_srvs/srv/Trigger

# Stage 7: Operator-confirmed bumpless arming (starts holding captured pose)
ros2 service call /commissioning/arm surgisuture_interfaces/srv/SetArmState "{arm: true, operator_confirmed: true}"

# Stage 8: Enable ultra-low-speed relative teleoperation (5 deg/s, +/-5 deg)
ros2 service call /commissioning/enable_teleop std_srvs/srv/SetBool "{data: true}"

# Emergency or normal DISARM at any time:
ros2 service call /commissioning/disarm std_srvs/srv/Trigger
# Software E-STOP:
ros2 service call /commissioning/trigger_estop surgisuture_interfaces/srv/TriggerEStop "{engage: true, reason: 'operator stop'}"
```

---

## 4. Generate Plots from Recorded CSV Telemetry

After a commissioning session stops, CSV logs are saved under `~/surgisuture_ws/reports/commissioning_logs/`:
```bash
ros2 run surgisuture_teleop plot_commissioning_telemetry \
  ~/surgisuture_ws/reports/commissioning_logs/<session_file>.csv
```
This outputs three plots (`*_positions_and_master.png`, `*_errors_and_velocity.png`, `*_voltage_pwm_comm.png`) in the same folder.
