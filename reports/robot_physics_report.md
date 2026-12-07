# SURGISUTURE AI — Robot Physics & Inertial Report

**Date:** 2026-12-05  
**Source CAD:** `SURGISUTURE_Assemblage_V2.step`  
**Simulation URDF:** `src/surgisuture_description/urdf/surgisuture_arm_sim.urdf` & `surgisuture_arm.urdf.xacro` (original baseline `surgisuture_arm.urdf` preserved unmodified)  
**Configuration Files:** `config/materials.yaml`, `config/servo_mass.yaml`, `config/physics.yaml`

---

## 1. Structural Plastic Material Configuration (Confirmation Pending)

| Material Preset | Solid Density (kg/m³) | Effective Density @ 0.90 Infill (kg/m³) | Surface Friction (`mu`) | Contact Stiffness `kp` (N/m) | Status |
|---|---:|---:|---:|---:|---|
| PLA | 1240 | 1116 | 0.45 | 200,000 | Configured |
| **PETG (Active Default)** | **1270** | **1143** | **0.50** | **180,000** | **Assumed — confirm filament & infill %** |
| ABS | 1040 | 936 | 0.55 | 160,000 | Configured |

> **Action Required:** Please confirm the physical 3D-printed filament (`pla`, `petg`, or `abs`) and infill fraction (`0.40`–`1.00`) in `src/surgisuture_simulation/config/materials.yaml` before locking the final inertial budget.

---

## 2. MG996R Servomotor Mass Reconciliation (Test 3 — PASS)

`SURGISUTURE_Assemblage_V2.step` embeds solid CAD models for all **6 arm servos** (`6 × 0.055 kg = 0.330 kg`) plus the **1 gripper servo** (`0.055 kg`, total `0.385 kg`). No duplicate mass was added.

| Servo | CAD Part | Mounted On Link | Actuated Joint | Gear Ratio | Mass (kg) | Link-Local CoM (m) |
|---|---|---|---|---:|---:|---|
| `servo_j1` | `J1_90_MG996R` | `base_link` | `joint_1` | `1:1` | 0.055 | `[0.01019, 0.00000, 0.03808]` |
| `servo_j2` | `J2_90_MG996R` | `link_1` | `joint_2` | `4:1` | 0.055 | `[0.01019, -0.02492, 0.00000]` |
| `servo_j3` | `J3_90_MG996R` | `link_2` | `joint_3` | `7:1` | 0.055 | `[0.00938, 0.02492, 0.14603]` |
| `servo_j4` | `J4_90_MG996R` | `link_3` | `joint_4` | `1:1` | 0.055 | `[0.07508, 0.01019, 0.00000]` |
| `servo_j5` | `J5_90_MG996R` | `link_4` | `joint_5` | `4:1` | 0.055 | `[0.06361, -0.02492, 0.00000]` |
| `servo_j6` | `J6_90_MG996R` | `link_5` | `joint_6` | `1:1` | 0.055 | `[0.07508, 0.01019, 0.00000]` |
| `servo_gripper` | `P_90_MG996R` | `link_6` | `gripper_left_finger_joint` | `1:1` (crank-slider) | 0.055 | `[0.03200, 0.01019, 0.00000]` |

---

## 3. Link Inertial Tensor Validation (Test 2 — PASS)

All 9 physical links have valid SI masses (`kg`), centers of mass (`m`), full 6-term inertia tensors (`kg·m²`), strictly positive eigenvalues, and satisfy the rigid-body triangle inequality ($\lambda_1 + \lambda_2 \ge \lambda_3$).

| Link | Mass (kg) | CoM `(x, y, z)` m | `Ixx / Iyy / Izz` (`kg·m²`) | Positive Definite | Triangle Ineq. |
|---|---:|---|---|:-:|:-:|
| `base_link` | 0.4008 | `(0.0015, 0.0000, 0.0278)` | `6.96e-4 / 7.10e-4 / 8.10e-4` | PASS | PASS |
| `link_1` | 0.3052 | `(0.0020, -0.0008, -0.0082)` | `4.40e-4 / 3.54e-4 / 3.77e-4` | PASS | PASS |
| `link_2` | 0.3663 | `(0.0015, 0.0181, 0.1117)` | `1.95e-3 / 1.64e-3 / 6.15e-4` | PASS | PASS |
| `link_3` | 0.3011 | `(0.0589, 0.0044, 0.0000)` | `2.66e-4 / 7.42e-4 / 7.79e-4` | PASS | PASS |
| `link_4` | 0.3055 | `(0.0465, -0.0008, 0.0000)` | `3.61e-4 / 3.80e-4 / 4.83e-4` | PASS | PASS |
| `link_5` | 0.3074 | `(0.0582, 0.0089, 0.0000)` | `2.94e-4 / 7.53e-4 / 8.09e-4` | PASS | PASS |
| `link_6` | 0.2064 | `(0.0305, 0.0029, 0.0000)` | `1.78e-4 / 2.30e-4 / 2.45e-4` | PASS | PASS |
| `gripper_left_finger_link` | 0.0050 | `(0.0932, 0.0054, 0.0024)` | `2.00e-6 / 2.00e-6 / 2.00e-6` | PASS | PASS |
| `gripper_right_finger_link` | 0.0050 | `(0.0932, -0.0054, -0.0024)` | `2.00e-6 / 2.00e-6 / 2.00e-6` | PASS | PASS |
| **Total** | **2.2027** | — | — | **9/9 PASS** | **9/9 PASS** |

---

## 4. Gazebo Harmonic Physics & Joint Dynamics (Test 6)

- **Physics Engine:** Gazebo Harmonic DART (`max_step_size = 0.001 s`, `1000 Hz`, gravity `[0, 0, -9.81] m/s²`).
- **Gazebo Harmonic Compliance:** All legacy Gazebo Classic `<mu1>/<kp>` tags were removed from `surgisuture_gazebo.xacro` and `surgisuture_arm_sim.urdf` and replaced with native SDF 1.9 `<surface><friction><ode>` and `<surface><contact><ode>` blocks.
- **Joint Dynamics:** Conservative damping (`0.12`–`0.45 N·m·s/rad`) and friction (`0.04`–`0.10 N·m`) scaled to each joint's planetary gear ratio (`J2 4:1`, `J3 7:1`, `J5 4:1`) in `config/physics.yaml`.
- **Live Gravity-Stability Run Status:** `PENDING_GAZEBO_INSTALL` on this Jetson host (`gz` not yet installed via `sudo apt-get install ros-jazzy-ros-gz ros-jazzy-gz-ros2-control ros-jazzy-ros2-controllers`). All static physics, inertia, and solver parameters validated cleanly.
