# SURGISUTURE AI — Physical 3-DOF Master–Slave Hardware Validation Report

**Responsible for ROS 2 & Robotic Integration**: Mustapha Laaraj  
**Active Hardware Scope**: J1, J2, J3 ONLY (J4, J5, J6 & gripper strictly inactive; external PID OFF)  
**Verified Serial Topology**: Master `/dev/ttyUSB0` (`MAC 4c:11:ae:a2:fa:40`), Slave `/dev/ttyUSB1` (`MAC 24:0a:c4:fc:65:58`)  
**Verified Slave Wiring**: PCA9685 `0x40` (`50 Hz`, `CH0/CH1/CH2` only), Feedback ADCs `J1=GPIO26`, `J2=GPIO25`, `J3=GPIO33` (Wi-Fi/BT disabled)

---

## 1. Validated Per-Joint Calibration & Mechanical Parameters (Persisted to ESP32 NVS `cal_mask = 7`)

| Joint | Gear Ratio (CAD) | Validated `vAt0` / `vAt180` | Fit `R²` | Stationary 500 Hz RMS | Max Robot Joint Stroke (`15°–165°` MG996R) | Calibration Evidence |
|---|---:|---:|---:|---:|---:|---|
| **J1** (`CH0`, `GPIO26`) | `1:1` direct | `2.7353 V` / `0.9403 V` | `0.99943` | `4.90 mV` (`0.49°`) | `150.0°` (`±75.0°`) | [servo_sweep_J1_20261214_140138.png](file:///home/team/surgisuture_ws/reports/commissioning_logs/servo_sweep_J1_20261214_140138.png) |
| **J2** (`CH1`, `GPIO25`) | `4:1` planetary | `2.8920 V` / `0.6347 V` | `0.99003` | `4.63 mV` (`0.37°`) | **`37.5°` (`±18.75°`)** | [j2_local_cal.csv](file:///home/team/surgisuture_ws/reports/commissioning_logs/j2_local_cal.csv), [test7_j2_scurve_pm12deg.png](file:///home/team/surgisuture_ws/reports/commissioning_logs/test7_j2_scurve_pm12deg.png) |
| **J3** (`CH2`, `GPIO33`) | `7:1` planetary | `2.7472 V` / `0.7150 V` | `0.98151` | `3.56 mV` (`0.32°`) | **`21.4°` (`±10.71°`)** | [j3_local_cal.csv](file:///home/team/surgisuture_ws/reports/commissioning_logs/j3_local_cal.csv), [test8_j3_scurve_pm12deg.png](file:///home/team/surgisuture_ws/reports/commissioning_logs/test8_j3_scurve_pm12deg.png) |

---

## 2. Commissioning Validation Matrix — Tested vs. Pending (Deliverable 20)

| Milestone | Status | Verified Experimental Evidence |
|---|---|---|
| Firmware Compilation & Flashing (`USB0` Master, `USB1` Slave) | **PASS** | `ESP32_Master_3DOF.ino` & `ESP32_Slave_PCA9685_3DOF.ino` (`378,729 B`, 28% flash) flashed & hash-verified |
| Software Unit Tests & ROS 2 Jazzy Build | **PASS** | `23 / 23` pytest passed; `colcon build --packages-select surgisuture_teleop surgisuture_bringup --symlink-install` clean |
| **Tests 1–4**: USB Serial, PCA9685 `0x40`, Passive 500 Hz Feedback & Current-Pose HOME | **PASS** | `0` CRC errors @ 50 Hz, `FULL-OFF` boot verified, `< 5 mV` stationary RMS on all 3 joints |
| **Test 5**: Bumpless Enable (J1, J2, J3) | **PASS** | All 3 joints arm cleanly (`ARMING → READY`, `0` faults, zero jump) |
| **Test 6**: J1 Individual S-Curve (`±20°`, `500 Hz` Quiet-Valley) | **PASS** | `24.0 s`, `0` faults, `1.5°` total backlash, `4.56 mV` (`0.46°`) hold RMS ([j1_post_mech_fix_summary.png](file:///home/team/surgisuture_ws/reports/noise_analysis/j1_post_mech_fix_summary.png)) |
| **Test 7**: J2 Individual S-Curve (`±12°` shaft / `±3°` arm) | **PASS** | `16.0 s`, `0` faults, **`RMS = 1.21°` shaft (`0.30°` arm)**, holds within `±1.24°` ([test7_j2_scurve_pm12deg.png](file:///home/team/surgisuture_ws/reports/commissioning_logs/test7_j2_scurve_pm12deg.png)) |
| **Test 8**: J3 Individual S-Curve (`±12°` shaft / `±1.7°` arm) | **PASS** | `16.0 s`, `0` faults, **`RMS = 1.69°` shaft (`0.24°` arm)**, holds within `±1.00°` ([test8_j3_scurve_pm12deg.png](file:///home/team/surgisuture_ws/reports/commissioning_logs/test8_j3_scurve_pm12deg.png)) |
| **Tests 9 & 10 (incl. Tests F & G)**: Full 3-DOF Physical Master–Slave Teleoperation (`1:1 / 4:1 / 7:1` mapping, balanced `10/40/70°/s` shaft = `10°/s` arm, `±1.0°` deadband) | **PASS** | **`1,331.0 s` (`22.2 min`, `66,549` samples), `0` faults!**<br>• J1 err RMS `1.96°` joint (`9.8°/s`)<br>• J2 err RMS **`0.44°`** joint (`40.0°/s` shaft = `10.0°/s` arm)<br>• J3 err RMS **`1.05°`** joint (`69.5°/s` shaft = `9.9°/s` arm)<br>CSV: [master_slave_3dof_20261214_173619.csv](file:///home/team/surgisuture_ws/reports/commissioning_logs/master_slave_3dof_20261214_173619.csv) |
| **Test 11**: Watchdog Safe-State Response (`HOLD_CURRENT_POSE`) | **PASS (Observed)** | Verified `LOCAL_WATCHDOG_TIMEOUT` freezes trajectory cleanly without jumping or dropping gravity-loaded arm |
| **Test 12**: Independent Hardware E-Stop Physical Switch Test | **PENDING OPERATOR** | Software E-Stop tested in unit tests; physical switch cut test pending dedicated operator check |
| **Test 13**: Read-Only Digital Twin / Dashboard Visual Verification | **PENDING OPERATOR** | Launch with `publish_gazebo_joint_states_sync:=true` to mirror measured J1–J3 robot radians to Gazebo/Dashboard |

---

## 3. Detailed Specialist Reports & Functional Code Inventory

- **Analog Feedback Noise Elimination (500 Hz Quiet-Valley)**: [SOFTWARE_NOISE_ELIMINATION_REPORT.md](file:///home/team/surgisuture_ws/reports/noise_analysis/SOFTWARE_NOISE_ELIMINATION_REPORT.md)
- **3-DOF Angular Mapping, Workspace & Freeze Analysis (12 Plots)**: [MASTER_SLAVE_MAPPING_AND_FREEZE_REPORT.md](file:///home/team/surgisuture_ws/reports/mapping_analysis/MASTER_SLAVE_MAPPING_AND_FREEZE_REPORT.md)
- **Build, Flash & Launch Instructions**: [BUILD_FLASH_LAUNCH_GUIDE.md](file:///home/team/surgisuture_ws/docs/hardware_commissioning/BUILD_FLASH_LAUNCH_GUIDE.md)
- **Unrelated Modules Preserved Untouched**: `surgisuture_vision`, `surgisuture_learning`, `surgisuture_simulation`, `surgisuture_mission`, `surgisuture_description`, and the teammate's Dashboard.
