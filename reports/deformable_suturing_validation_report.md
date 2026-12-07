# SURGISUTURE AI — Experimental Validation Report: Deformable Silicone Suturing Co-Simulation

> **Scope & Safety Notice:** This report documents an experimental robotics and biomechanics simulation limited strictly to a **synthetic silicone training pad** under human supervision. It is NOT validated for clinical, biological, or autonomous surgical use.

---

## 1. Executive Summary

The SURGISUTURE AI simulation has been upgraded from empty-space kinematic trajectory replay above a rigid silicone box to a **physically consistent Gazebo Harmonic + 3D Tetrahedral FEM co-simulation** executing the complete 15-stage deterministic suturing mission with two full curved-needle bites across a split-node incised silicone model.

| Metric | Experiment 1 (Standalone 3D FEM Single Bite) | Experiment 2 (Live 15-Stage Gazebo + 3D FEM Co-Sim) |
|---|---|---|
| Mission outcome | Single controlled bite PASS | **15/15 stages `MISSION_COMPLETE`**, `0` errors, `0` unintended needle drops (`86.22 s`) |
| Sharp needle tip min Z (surface = `80.00 mm`) | `74.50 mm` (`5.50 mm` depth) | **Pair 0: `75.12 mm` (`4.88 mm`)** / **Pair 1: `75.24 mm` (`4.76 mm`)** |
| Physical interaction regimes traversed | All 4 (`FREE_SPACE` -> `SURFACE_INDENTATION` -> `PENETRATION_AND_TRAVERSAL` -> `EXIT_BREAKTHROUGH`) | **All 4 regimes on BOTH Pair 0 and Pair 1** |
| Puncture / Exit breakthrough events | `1` puncture / `1` exit | **`2` punctures / `2` exits** |
| Peak reaction force `|F|` | `1.574 N` (`F_z` peak `1.359 N` + puncture drop) | **Pair 0: `1.566 N`** / **Pair 1: `1.542 N`** |
| Max 3D FEM silicone deformation | `0.646 mm` | **Pair 0: `0.725 mm`** / **Pair 1: `0.702 mm`** |
| Split-node incision opening (`1.000 mm` rest) | `1.166 mm` (`+16.6%`) | **`1.192 mm` (`+19.2%`)** |
| Real-time 3D FEM solver latency (Jetson ARM64) | `mean = 1.09 ms`, `max = 2.67 ms` | **`mean = 0.81 ms`, `max = 5.83 ms`** (25 Hz budget = `40.0 ms`) |
| Recorded LeRobot-v2 FEM episodes (`obs_dim=27`) | N/A (standalone) | **`16` episodes**, all `obs_dim=27`, `gripper_measured_position = null` |

---

## 2. Architecture & Single-Owner Physics Separation

To eliminate conflicting physics solvers while preserving the existing ROS 2 Jazzy + Gazebo Harmonic architecture:

- **Gazebo Harmonic (`gz-sim 8.15`, DART)** exclusively owns:
  - 6-DOF slave robot joint dynamics (`gz_ros2_control`, `joint_trajectory_controller`, `gripper_controller`),
  - Rigid collision geometry of Zone B (`needle_holder`), Zone D (`needle_reposition_station`), and the `70 mm` rigid silicone fixture base (`models/silicone_skin/model_cosim.sdf`),
  - Atomic 3-way `DetachableJoint` needle handoffs (`holder <-> gripper <-> reposition`).
- **Real-Time 3D Tetrahedral FEM Co-Simulation Node (`silicone_fem_cosim_node.py`, 25 Hz)** exclusively owns:
  - The deformable `165.56 × 116.75 × 10.0 mm` silicone training pad (`891` nodes, `3,456` positive-volume linear tetrahedra, `221` bottom-bonded Dirichlet nodes at `z = 70 mm`, `7` split-node incision lip pairs along `y = -30 mm`),
  - 3-regime physical needle–silicone mechanics (`SURFACE_INDENTATION` -> puncture threshold `F_puncture = 1.40 N` -> `PENETRATION_AND_TRAVERSAL` with cutting `0.42 N` + shaft sliding friction `mu = 0.35` + lateral elastic wall stiffness `160 N/m` -> `EXIT_BREAKTHROUGH`),
  - Real-time publication of `/cosim/reaction_wrench` (`WrenchStamped`), `/cosim/interaction_state`, authoritative `/suturing/contact_state`, `/cosim/deformed_silicone_mesh` (`Marker` `TRIANGLE_LIST`), and `/cosim/reaction_force_marker` (`Marker` `ARROW`).
- **SOFA Framework Drop-In Backend:** `sofa/silicone_suturing_sofa.py` loads the exact same Gmsh 2.2 volumetric mesh (`silicone_pad_incised.msh`) with `TetrahedronFEMForceField (method="large")` and matches the `/cosim/*` ROS 2 contract for `x86_64` workstations or Jetson builds with swap (see `reports/gazebo_sofa_feasibility_report.md`).

---

## 3. Root Causes Corrected (Phase 1)

1. **Needle-Tip Kinematics vs. Arc-Belly Offset:** Replaced approximate arc-belly IK with exact 4×4 `T_tool0_to_needle` sharp-tip IK (`solve_ik_needle_tip` in `kinematics.py`) plus static `needle_frame -> needle_tip_frame` TF (`[0.0, +15.608, -3.520] mm`).
2. **Zone B & Zone D Collision-Free Grasp:** Identified `3.6 mm` right-finger interference against `holder_pillar_swage_col` at `phi = -42°` and `1.5 mm` `link_6` interference in Zone D at `pitch = 0.35`. Shifted grasp to `phi = -15°` (`23.1 mm` from sharp tip, centered inside the `28 mm` open cutout) with `pitch = 0.65 rad, J6 = -1.15 rad`, yielding **`+3.8 mm` clearance in Zone B** and **`+14.6 mm` clearance in Zone D**.
3. **Zone C Wrist & Needle Clearance Above Rigid `70 mm` Fixture:** Added a direct `link_6` vertical clearance floor (`z_l6 >= 148 mm`) in `solve_ik_needle_tip`, guaranteeing `L6_min_z >= 87.0 mm`, `finger_min_z >= 78.4 mm`, and `needle_arc_min_z >= 72.9 mm` across all Pair 0 and Pair 1 waypoints while driving the sharp tip `4.8–5.5 mm` below the `80.0 mm` silicone surface (`<= 0.09 mm` IK tip error).
4. **Removal of Rigid-Box Z-Offsets:** Removed the artificial `+9/+11 mm` upward trajectory offsets that previously kept the needle floating in empty space.

---

## 4. Experiment 1 — Standalone Single-Bite 3D FEM Validation

Executed independently before Gazebo integration (`silicone_fem_engine.py` on `silicone_pad_incised.npz`, provisional Shore 00-30 soft silicone: `E = 30 kPa`, `nu = 0.38`, `rho = 1070 kg/m^3`, `F_puncture = 1.40 N`):

- **Regimes verified:** `FREE_SPACE` -> `SURFACE_INDENTATION` -> `PENETRATION_AND_TRAVERSAL` -> `EXIT_BREAKTHROUGH` -> `FREE_SPACE`.
- **Force profile:** Elastic indentation buildup to `1.359 N` normal (`1.574 N` total magnitude), followed by a crisp post-puncture drop into sustained cutting + Coulomb friction (`~0.5–0.9 N`) during sub-incision traversal (`z = 74.50 mm`), and elastic unloading upon exit breakthrough (`z = 80.50 mm`).
- **Deformation & incision response:** Peak 3D nodal displacement `0.646 mm`; split-node incision lips widened from `1.000 mm` to `1.166 mm`.
- **Plot:** `reports/fem_single_bite_validation.png`.

---

## 5. Experiment 2 — Live 15-Stage Gazebo Harmonic + 3D FEM Co-Simulation

Executed end-to-end via:
```bash
ros2 launch surgisuture_simulation surgical_training.launch.py \
  use_gazebo:=true headless:=true use_rviz:=false use_fem_cosim:=true \
  auto_start:=true record_episodes:=true
```

### 5.1 Stage-by-Stage Execution Timeline (`86.22 s`, `0` Errors, `0` Needle Drops)

| Stage | Name | Entry Time (s) | Needle Owner | FEM Regimes | Peak `|F|` (N) | Max Depth (mm) | Max Deform (mm) |
|---|---|---:|---|---|---:|---:|---:|
| 01 | `GO_HOME` | 13.0 | `holder` | `FREE_SPACE` | 0.000 | 0.00 | 0.000 |
| 02 | `APPROACH_NEEDLE_HOLDER` | 16.1 | `holder` | `FREE_SPACE` | 0.000 | 0.00 | 0.000 |
| 03 | `ALIGN_GRIPPER` | 19.6 | `holder` | `FREE_SPACE` | 0.000 | 0.00 | 0.000 |
| 04 | `GRASP_NEEDLE` | 21.1 | `holder -> gripper` | `FREE_SPACE` | 0.000 | 0.00 | 0.000 |
| 05 | `VERIFY_GRASP` | 22.6 | `gripper` | `FREE_SPACE` | 0.000 | 0.00 | 0.000 |
| 06 | `RETRACT_FROM_HOLDER` | 23.0 | `gripper` | `FREE_SPACE` | 0.000 | 0.00 | 0.000 |
| 07 | `APPROACH_SILICONE` | 25.3 | `gripper` | `FREE_SPACE` | 0.000 | 0.00 | 0.000 |
| 08 | `ALIGN_WITH_FIRST_SUTURE_PAIR` | 29.2 | `gripper` | `FREE_SPACE` | 0.000 | 0.00 | 0.000 |
| **09** | **`EXECUTE_FIRST_SUTURE_PAIR` (Pair 0)** | **31.3** | **`gripper`** | **`FREE -> INDENT -> PENETRATE -> EXIT`** | **1.566** | **4.88** | **0.725** |
| 10 | `VERIFY_SUTURE_RESULT` | 42.8 | `gripper` | `FREE_SPACE` | 0.000 | 0.00 | 0.000 |
| 11 | `REPOSITION_NEEDLE` (Zone D) | 43.2 | `gripper -> repo -> gripper` | `FREE_SPACE` | 0.000 | 0.00 | 0.000 |
| 12 | `VERIFY_NEW_GRASP` | 54.8 | `gripper` | `FREE_SPACE` | 0.000 | 0.00 | 0.000 |
| **13** | **`EXECUTE_NEXT_SUTURE_PAIR` (Pair 1)** | **57.2** | **`gripper`** | **`FREE -> INDENT -> PENETRATE -> EXIT`** | **1.542** | **4.76** | **0.702** |
| 14 | `DEPOSIT_NEEDLE` (Zone B) | 73.0 | `gripper -> holder` | `FREE_SPACE` | 0.000 | 0.00 | 0.000 |
| 15 | `RETURN_HOME` | 81.4 | `holder` | `FREE_SPACE` | 0.000 | 0.00 | 0.000 |
| — | `MISSION_COMPLETE` | 84.7 | `holder` | `FREE_SPACE` | — | — | — |

### 5.2 Extended Episode Recording (`surgisuture_lerobot_v2_fem`)

- **Output directory:** `datasets/surgisuture_episodes/mission_001/` (`16` episodes: `ep_001`..`ep_016`).
- **Schema verification:** Every episode has `observation_state_dim = 27` (`slave_q[6] + ee_pose[7] + needle_pose[7] + reaction_wrench_n_nm[6] + max_silicone_deformation_mm[1]`), `gripper_has_position_sensor = false`, and `gripper_measured_position = null`.
- **Recorded physical interaction signals:**
  - `ep_010_Stage_09_EXECUTE_FIRST_SUTURE_PAIR`: `230` frames, `max_reaction_force_n = 1.566 N`, `max_silicone_deformation_mm = 0.725 mm`.
  - `ep_014_Stage_13_EXECUTE_NEXT_SUTURE_PAIR`: `315` frames, `max_reaction_force_n = 1.542 N`, `max_silicone_deformation_mm = 0.699 mm`.
- **Telemetry plot:** `reports/exp2_live_cosim_validation.png`.

---

## 6. Remaining Physical & Architectural Limitations (Honest Assessment)

1. **Provisional Silicone Material Parameters:** `E = 30 kPa`, `nu = 0.38`, `F_puncture = 1.40 N`, `F_cut = 0.42 N`, and `mu_slide = 0.35` are documented provisional Shore 00-30 soft-silicone values (`config/deformable_silicone_fem.yaml`). They must be calibrated by physical indentation/puncture load-cell testing on the actual SURGISUTURE silicone pad.
2. **Linear P1 Tetrahedral FEM vs. Nonlinear Hyperelasticity:** The real-time Jetson solver uses pre-factored linear elasticity (`P1` tetrahedra with `nu = 0.38` locking calibration) to achieve `0.81 ms/solve` at 25 Hz. Large-strain hyperelasticity (Neo-Hookean / Ogden) and permanent plastic tearing / suture thread tensioning are not yet modeled (the SOFA scene `sofa/silicone_suturing_sofa.py` enables corotational `method="large"` when run with SOFA installed).
3. **One-Way Reaction Force Reporting vs. Bidirectional Admittance Coupling:** Gazebo drives the robot position trajectories (`joint_trajectory_controller`) and streams the needle pose to the FEM engine, while the FEM engine computes and publishes the 6-axis reaction wrench and deformed mesh for visualization, monitoring, and policy learning. Applying the FEM reaction wrench back onto the Gazebo needle/joints via a closed-loop admittance controller is a clear next step for force-sensitive control.
4. **No Suture Thread & Knot Physics:** Only the curved surgical needle–silicone interaction is simulated; flexible suture filament drag, cinching, and wound-closure knotting are out of scope of this phase.
5. **SOFA Binary Availability on ARM64:** SOFA Framework has no Ubuntu 24.04 `aarch64` `apt` package and compiling from source on a `7.2 GiB RAM / 0 B swap` Jetson Orin Nano risks OOM; hence the native real-time 3D FEM backend runs on Jetson while the identical `.msh` mesh and ROS 2 topics support drop-in SOFA execution on `x86_64` or a swap-enabled build.
6. **Hardware Sensor Fidelity:** The MG996R 360° gripper has no position feedback sensor; the dataset intentionally preserves `gripper_measured_position = null`.
