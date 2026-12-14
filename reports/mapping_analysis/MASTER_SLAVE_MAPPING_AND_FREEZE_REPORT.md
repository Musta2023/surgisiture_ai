# SURGISUTURE AI — Physical 3-DOF Master–Slave Angular Mapping, Motion Amplitude & Control Freeze Report

**Responsible for ROS 2 & Robotic Integration**: Mustapha Laaraj  
**Active Joints**: J1, J2, J3 ONLY (J4, J5, J6 & gripper strictly inactive)  
**Preserved**: 500 Hz Quiet-Valley feedback filter, 3rd-order Jerk-Limited S-Curve, zero-motion current-pose init, external PID OFF, local watchdog (`600 ms` validated on Jetson Nano) & hardware E-Stop.

---

## 1. Root-Cause Summary (Before Fix)

Audited baseline: [master_slave_3dof_20261214_164213.csv](file:///home/team/surgisuture_ws/reports/commissioning_logs/master_slave_3dof_20261214_164213.csv) (`t = 20.0–44.7 s`, froze at `t = 44.72 s`).

1. **Small Motion Amplitude**: [physical_teleop_mapper.py](file:///home/team/surgisuture_ws/src/surgisuture_teleop/surgisuture_teleop/physical_teleop_mapper.py) did NOT multiply Master displacement by CAD gear ratios (`J1=1:1`, `J2=4:1`, `J3=7:1` from [joint_limits.yaml](file:///home/team/surgisuture_ws/src/surgisuture_description/config/joint_limits.yaml)) → baseline `motion_gain` was **`0.25`** on J2 (4× too small) and **`0.143`** on J3 (7× too small).
2. **Global Control Freeze (`t = 44.72 s`)**: Master J1 started at `2896 mV` and crossed `3120 mV` (`sat_mask = 0x01`) at `+19.49°` → old mapper returned early and starved `/physical_slave/command_deg` for **all 3 joints** → Slave local watchdog tripped `LOCAL_WATCHDOG_TIMEOUT (0x0010)` and froze all 3 joints.
3. **Slow / Step-by-Step Motion & Rest Oscillation**: Sharing a single `5°/s` shaft speed meant J2 arm moved at `1.25°/s` and J3 arm at `0.71°/s`, while `9–18 mV` Master ADC noise × `4:1 / 7:1` caused small rest chatter.

---

## 2. Implemented Functional Corrections

1. **Exact Joint-Space ↔ Servo-Shaft Mapping & Workspace Calculator** ([physical_teleop_mapper.py](file:///home/team/surgisuture_ws/src/surgisuture_teleop/surgisuture_teleop/physical_teleop_mapper.py)):
   - `master_delta[i] = master_rel_pot_deg[i] / master_gear_ratio[i]`
   - `slave_joint_target[i] = slave_joint_home[i] + direction[i] * motion_scale[i] * master_delta[i]`
   - `servo_target_raw[i] = servo_home[i] + transmission_direction[i] * gear_ratio[i] * (slave_joint_target[i] - slave_joint_home[i])`
   - Publishes explicit saturation reasons (`SERVO_MECH_MIN/MAX`, `COMMISSIONING_ENVELOPE_MIN/MAX`, `MASTER_ADC_SATURATED_J{i}`) on `/commissioning/mapping_diagnostics`, logs available articulation workspace at HOME, and converts `JointFeedbackState.follower_commanded_positions` to **robot articulation radians**.
2. **Single-Joint Master Saturation Isolation**: Saturating one Master pot holds ONLY that joint while healthy joints continue tracking (eliminating the `t = 44.7 s` global freeze without weakening watchdog protection).
3. **Zero-Chatter `±1.0°` (`±12 mV`) Smooth Hysteresis Deadband** ([physical_teleop_mapper.py](file:///home/team/surgisuture_ws/src/surgisuture_teleop/surgisuture_teleop/physical_teleop_mapper.py)): Eliminates rest oscillation (`0.000°` PWM jitter at rest) without the `8.2° / 32.7° / 57.3°` staircase jumps that `0.1 V` rounding would cause.
4. **Balanced `1× / 4× / 7×` Gearbox-Scaled Online S-Curve + Terminal Linear Flare** ([ESP32_Slave_PCA9685_3DOF.ino](file:///home/team/surgisuture_ws/firmware/ESP32_Slave_PCA9685_3DOF/ESP32_Slave_PCA9685_3DOF.ino) & [motion_pipeline.py](file:///home/team/surgisuture_ws/src/surgisuture_teleop/surgisuture_teleop/motion_pipeline.py)):
   - `SLOW` profile (`10°/s` base joint speed) → **`10 / 40 / 70°/s` servo shaft** = equal **`10.0°/s` physical arm speed** on J1, J2, and J3, with critically damped terminal flare (`3.0 * d`) and `FAULT_CLEAR` sequence reset (`gHasRxCmdSeq = false`).
5. **Jetson-Synced Watchdog, Profile & Envelope** ([hardware_safety_manager.py](file:///home/team/surgisuture_ws/src/surgisuture_teleop/surgisuture_teleop/hardware_safety_manager.py) & [hardware_commissioning.yaml](file:///home/team/surgisuture_ws/src/surgisuture_bringup/config/hardware_commissioning.yaml)): Validated `600 ms` watchdog synced on `hardware_check`.

---

## 3. Live Hardware Validation Results (Tests A, C, D, E, F, G — ALL PASSED)

| Validation Test | Observed Result | Evidence |
|---|---|---|
| **Test A (Software Mapping, Workspace & Saturation)** | **PASS (`23 / 23` pytest)** | Exact `1:1 / 4:1 / 7:1` gain `1.000`, asymmetric & negative direction workspace, single-joint saturation isolation, `±1.0°` hysteresis deadband |
| **Tests D & E (Online S-Curve & Reversal)** | **PASS (`23 / 23` pytest + Live)** | Smooth mid-flight target updates & reversals within strict vel/acc/jerk bounds, `< 0.02°` settle, zero overshoot |
| **Test C (Articulation Motion Gain @ `5°/s`, `528.7 s`)** | **J3 = `0.972`, J1 = `0.904`, J2 = `0.752`** (`0` faults) | [master_slave_3dof_20261214_171105.csv](file:///home/team/surgisuture_ws/reports/commissioning_logs/master_slave_3dof_20261214_171105.csv) (`26,436` samples, `0` freezes) |
| **Tests F & G (Final Long-Duration Balanced `10/40/70°/s` + Deadband 3-DOF)** | **PASS — `1,331.0 s` (`22.2 min`), `0` FAULTS!** | [master_slave_3dof_20261214_173619.csv](file:///home/team/surgisuture_ws/reports/commissioning_logs/master_slave_3dof_20261214_173619.csv) (`66,549` TELEOP samples):<br>• **J1 (`1:1`)**: `p99_vel = 9.8°/s` (`9.8°/s` arm), `err_rms = 1.96°` joint<br>• **J2 (`4:1`)**: `p99_vel = 40.0°/s` (`10.0°/s` arm), **`err_rms = 0.44°` joint**<br>• **J3 (`7:1`)**: `p99_vel = 69.5°/s` (`9.93°/s` arm), **`err_rms = 1.05°` joint** |

---

## 4. Honest Mechanical Workspace Limitation (Section 9 & 18)

| Joint | Ratio (CAD) | MG996R Permanent Limits (`15°–165°`) | Max Achievable Robot Joint Stroke (if centered @ `90°`) | Requirement for `90°`–`180°` Joint Stroke |
|---|---:|---|---:|---|
| **J1** | `1:1` | `15°..165°` (`150°`) | **`150.0°` (`±75.0°`)** | Achieved (re-index horn near `90°` for symmetry) |
| **J2** | `4:1` | `15°..165°` (`150°`) | **`37.5°` (`±18.75°`)** *(`45°` hard stop-to-stop)* | Physically requires **`360°–720°`** servo rotation → needs multi-turn servo (`STS3215`/Dynamixel), continuous servo + output encoder, or lower gear ratio |
| **J3** | `7:1` | `15°..165°` (`150°`) | **`21.4°` (`±10.71°`)** *(`25.7°` hard stop-to-stop)* | Physically requires **`630°+`** servo rotation → needs multi-turn actuator or lower gear ratio |

---

## 5. Final 12 Diagnostic & Before-vs-After Plots (`reports/mapping_analysis/`)

Generated from the **`1,331.0 s` zero-fault final run** vs. pre-fix baseline:
1. [final_3dof_1to1_01_master_vs_slave_articulation.png](file:///home/team/surgisuture_ws/reports/mapping_analysis/final_3dof_1to1_01_master_vs_slave_articulation.png)
2. [final_3dof_1to1_02_master_vs_slave_displacement_xy.png](file:///home/team/surgisuture_ws/reports/mapping_analysis/final_3dof_1to1_02_master_vs_slave_displacement_xy.png)
3. [final_3dof_1to1_03_unclamped_vs_clamped_servo_target.png](file:///home/team/surgisuture_ws/reports/mapping_analysis/final_3dof_1to1_03_unclamped_vs_clamped_servo_target.png)
4. [final_3dof_1to1_04_target_scurve_measured_shaft.png](file:///home/team/surgisuture_ws/reports/mapping_analysis/final_3dof_1to1_04_target_scurve_measured_shaft.png)
5. [final_3dof_1to1_05_motion_gain_per_joint.png](file:///home/team/surgisuture_ws/reports/mapping_analysis/final_3dof_1to1_05_motion_gain_per_joint.png)
6. [final_3dof_1to1_06_shaft_and_joint_velocities.png](file:///home/team/surgisuture_ws/reports/mapping_analysis/final_3dof_1to1_06_shaft_and_joint_velocities.png)
7. [final_3dof_1to1_07_tracking_errors.png](file:///home/team/surgisuture_ws/reports/mapping_analysis/final_3dof_1to1_07_tracking_errors.png)
8. [final_3dof_1to1_08_saturation_events.png](file:///home/team/surgisuture_ws/reports/mapping_analysis/final_3dof_1to1_08_saturation_events.png)
9. [final_3dof_1to1_09_state_and_fault_timeline.png](file:///home/team/surgisuture_ws/reports/mapping_analysis/final_3dof_1to1_09_state_and_fault_timeline.png)
10. [final_3dof_1to1_10_command_reception_frequency.png](file:///home/team/surgisuture_ws/reports/mapping_analysis/final_3dof_1to1_10_command_reception_frequency.png)
11. [final_3dof_1to1_11_communication_latency.png](file:///home/team/surgisuture_ws/reports/mapping_analysis/final_3dof_1to1_11_communication_latency.png)
12. [final_3dof_1to1_12_before_vs_after_comparison.png](file:///home/team/surgisuture_ws/reports/mapping_analysis/final_3dof_1to1_12_before_vs_after_comparison.png)
