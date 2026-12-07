# SURGISUTURE AI — Phase A Robot Model Audit

**Date:** 2026-12-05  
**Workspace:** `/home/team/surgisuture_ws`  
**Audited Model:** `src/surgisuture_description/urdf/surgisuture_arm.urdf` & `surgisuture_arm.urdf.xacro`  
**Source CAD:** `SURGISUTURE_Assemblage_V2.step` (115 leaf parts across `G0_Ensemble_rigide`..`G6_Ensemble_rigide`)

---

## 1. Existing Package & Host Environment Audit

| Component | Status | Findings |
|---|---|---|
| `surgisuture_description` | Present (built) | Contains modular Xacro (`surgisuture_arm.urdf.xacro`, `surgisuture_arm_macro.xacro`, `surgisuture_materials.xacro`, `surgisuture_ros2_control.xacro`, `surgisuture_gazebo.xacro`), standalone `surgisuture_arm.urdf`, 16 visual STLs, 9 collision STLs, `joint_limits.yaml`, `display.rviz`, `display.launch.py`, `joint_state_gui.py`. |
| `surgisuture_simulation` | Present (built) | Contains `worlds/surgisuture_empty.sdf`, `config/surgisuture_controllers.yaml`, `config/ros_gz_bridge.yaml`, `launch/gazebo.launch.py`. |
| `surgisuture_interfaces` | Present (built) | Defines `SuturingPointPair.msg`, `ExecuteSuturingStep.action`, `HardwareStatus.msg`, `JointFeedbackState.msg`, `SafetyState.msg`, `ServoCalibration.msg`, `SetArmState.srv`, `TriggerEStop.srv`. |
| `surgisuture_control` | Present (built) | Defines C++ `JointSafetyGuard` (disarmed start, NaN/Inf check, E-stop latch, position/velocity bounds). |
| ROS 2 Jazzy (`/opt/ros/jazzy`) | Installed | `robot_state_publisher`, `rviz2`, `urdf`, `urdf_parser_plugin`, `trajectory_msgs` installed. |
| **Gazebo Harmonic (`gz sim`)** | **NOT YET INSTALLED** | `gz`, `ros-jazzy-ros-gz`, `ros-jazzy-gz-ros2-control`, `ros-jazzy-ros2-controllers`, and `ros-jazzy-xacro` are available via `apt` but not yet installed on this Jetson host (`sudo` requires user password). All SDF/URDF/Xacro/ROS 2 artifacts can be built and validated structurally/kinematically/via live ROS 2 nodes now; live `gz sim` runtime validation requires installing those apt packages. |

---

## 2. Existing Robot Structure (Links & Joints)

- **Links (11 total):** `world` (virtual), `base_link`, `link_1`..`link_6`, `gripper_left_finger_link`, `gripper_right_finger_link`, `tool0` (virtual TCP at `x = +0.12222 m` from `link_6`).
- **Main Revolute Joints (6 DOF):**
  - `joint_1` (`base_link -> link_1`): `Z` axis at `(0, 0, 0.135) m`, direct drive `1:1`, limits `[-1.5708, +1.5708] rad`.
  - `joint_2` (`link_1 -> link_2`): `Y` axis at `(0, 0, 0) m`, planetary reducer `4:1` (20T sun / 60T ring), limits `[-1.5708, +1.5708] rad`.
  - `joint_3` (`link_2 -> link_3`): `Y` axis at `(0, -0.060, 0.150) m`, planetary reducer `7:1` (12T sun / 72T ring), limits `[-1.5708, +2.0944] rad`.
  - `joint_4` (`link_3 -> link_4`): `X` axis at `(0.122575, 0, 0) m`, direct drive `1:1`, limits `[-1.5708, +1.5708] rad`.
  - `joint_5` (`link_4 -> link_5`): `Y` axis at `(0.053424, +0.030, 0) m`, planetary reducer `4:1` (20T sun / 60T ring), limits `[-1.5708, +1.5708] rad`.
  - `joint_6` (`link_5 -> link_6`): `X` axis at `(0.122576, 0, 0) m`, direct drive `1:1`, limits `[-1.5708, +1.5708] rad`.
- **Gripper Structure (Parallel Crank-Slider):**
  - Driven by `P_90_MG996R` → `P_10_Disque_manivelle` (`r = 7.5 mm`) → `P_11_Bielle_1/2` (`L = 12.0 mm`) → `P_12_Coulisseau_et_mors_1/2`.
  - Modeled as two symmetric prismatic joints: `gripper_left_finger_joint` (`+Y`, `[0, 0.006] m`) and `gripper_right_finger_joint` (`-Y`, `[0, 0.006] m`, `<mimic>` of left jaw). Total jaw opening: `0..12 mm`.
- **Forward Kinematics Verification vs STEP CAD:**
  - Maximum link origin error across all 7 rigid groups at CAD pose: **0.0006 mm** (verified live on ROS 2 `robot_state_publisher` + `tf2`).

---

## 3. Inertial & MG996R Servo Mass Audit

| Link | Current Mass (kg) | Positive Definite | Triangle Ineq. | Min Eigenvalue (kg·m²) | Embedded MG996R in STEP |
|---|---:|---|---|---:|---|
| `base_link` (`G0`) | 0.4008 | Yes | Yes | `6.96e-04` | `J1_90_MG996R` (55 g) |
| `link_1` (`G1`) | 0.3052 | Yes | Yes | `3.51e-04` | `J2_90_MG996R` (55 g) |
| `link_2` (`G2`) | 0.3663 | Yes | Yes | `4.84e-04` | `J3_90_MG996R` (55 g) |
| `link_3` (`G3`) | 0.3011 | Yes | Yes | `2.64e-04` | `J4_90_MG996R` (55 g) |
| `link_4` (`G4`) | 0.3055 | Yes | Yes | `3.51e-04` | `J5_90_MG996R` (55 g) |
| `link_5` (`G5`) | 0.3074 | Yes | Yes | `2.67e-04` | `J6_90_MG996R` (55 g) |
| `link_6` (`G6` body) | 0.2064 | Yes | Yes | `1.78e-04` | `P_90_MG996R` (55 g — gripper actuator) |
| `gripper_left_finger_link` | 0.0050 | Yes | Yes | `2.00e-06` | — (CAD jaw mass 2.58 g, DART floor 5 g) |
| `gripper_right_finger_link` | 0.0050 | Yes | Yes | `2.00e-06` | — (CAD jaw mass 2.58 g, DART floor 5 g) |
| **Total** | **2.2027** | All Valid | All Valid | — | **6 arm servos (330 g) + 1 gripper servo (55 g) = 385 g** |

### Key Mass & Material Findings
1. **No Double-Counting Risk Already Caught:** The STEP assembly ALREADY models all **6 arm MG996R servos** (`J1_90`..`J6_90`, mounted on `base_link`..`link_5` respectively, `6 × 55 g = 330 g`) PLUS the **7th gripper MG996R servo** (`P_90_MG996R`, mounted on `link_6`, `55 g`). Each servo's exact volume (`36,247 mm³`), bounding box (`54.8 × 20.0 × 51.0 mm`), and CoM in the CAD frame were already counted once at `0.055 kg`. We must NOT add another `55 g` on top of existing link masses.
2. **Unconfirmed Plastic Material & Infill:** Current masses assumed an effective structural plastic density of `1150 kg/m³` (high-infill PLA/PETG). The exact filament (PLA vs PETG vs ABS) and print infill percentage (`40%`–`100%`) are not yet confirmed in workspace config and must be parameterized in `config/materials.yaml` and `config/servo_mass.yaml` with clear documentation and user confirmation request.

---

## 4. Mesh, Collision & Gazebo Harmonic Compatibility Audit

### Mesh Scale & References
- All 16 visual STLs and 9 collision STLs are correctly scaled in **meters** (converted `×0.001` from mm STEP) and referenced via valid `package://surgisuture_description/meshes/...` URIs.
- **Defect 1 — Non-watertight collision mesh:** `meshes/collision/link_6.stl` (`2039` faces) has `watertight=False`. Needs regeneration as a clean watertight convex hull / primitive composite.
- **Defect 2 — Over-detailed collision face counts:** `base_link` (`1804` faces), `link_5` (`1422`), `link_6` (`2039`) can be simplified further (primitive cylinders/boxes + low-poly convex hulls ≤ 400 faces) for real-time DART physics performance on Jetson Orin Nano.

### Self-Collision Audit
- **Non-adjacent links:** **Zero penetration** at both `q = 0` (L-pose) and CAD pose (minimum clearance `11.1 mm` between `link_3` and `link_5` at CAD pose; `15.4 mm` between `link_1` and `link_4`).
- **Adjacent links:** Expected mechanical overlap (`8.8 mm`–`41.6 mm`) inside bearing cartridges (`link_1↔link_2`, `link_2↔link_3`, `link_4↔link_5`) and gripper guide (`link_6↔gripper_*`). SDF/DART ignores parent-child joint collisions automatically.
- **Defect 3 — Self-collision not explicitly enabled:** `surgisuture_gazebo.xacro` does not set `<self_collide>true</self_collide>`, so Gazebo Harmonic defaults to `false` (disabling non-adjacent self-collision detection). Must enable `<self_collide>true</self_collide>` on robot links and configure `collide_bitmask` / initial jaw gap for the two sibling gripper fingers (`gripper_left_finger_link` ↔ `gripper_right_finger_link`) so they do not start interpenetrating at `q = 0`.

### Gazebo Harmonic Compatibility Defects Found
- **Defect 4 — Gazebo Classic ODE shorthand tags in `surgisuture_gazebo.xacro` and `surgisuture_arm.urdf`:**
  - Existing files use `<mu1>`, `<mu2>`, `<kp>`, `<kd>`, `<minDepth>` inside `<gazebo reference="...">`. While `sdformat`'s URDF converter translates some legacy tags, Gazebo Harmonic (`sdf 1.9`, DART physics) natively uses `<surface><friction><ode><mu>`, `<mu2>`, `<surface><contact><ode><kp>`, `<kd>`, `<min_depth>`, `<max_vel>`, and `<collision>` surface blocks.
- **Defect 5 — Missing Gazebo Harmonic contact sensors & detachable joint plugin:**
  - Required for Phase E (`DetachableJoint` for needle grasp/release), Phase G/H (needle–silicone contact monitoring via `gz-sim-contact-system` + `<sensor type="contact">`), and realistic surgical training world (`surgisuture_training.world.sdf`).
- **Defect 6 — Original URDF preservation:**
  - Per execution rules, `surgisuture_arm.urdf` must remain preserved as the original baseline reference. The enhanced Gazebo Harmonic physics/material/self-collision configuration will be provided cleanly via modular Xacro + `surgisuture_arm_sim.urdf` (and configurable YAML files) without overwriting the original baseline URDF.

---

## 5. Summary of Required Modifications (Phases B–J)

1. **Phase B:** Create `config/materials.yaml` (PLA/PETG/ABS densities, visual vs physical properties) and `config/servo_mass.yaml` (exact 6 arm + 1 gripper MG996R masses, CAD CoMs, cuboid/CAD inertia breakdown, zero double-counting) and verify all link inertia tensors.
2. **Phase C:** Create `config/physics.yaml` (DART 1 kHz solver, joint damping/friction/limits, Harmonic contact params), repair `col/link_6.stl` watertightness & decimate collision hulls, enable non-adjacent `<self_collide>true</self_collide>`, and replace legacy `<mu1>/<kp>` tags with native Gazebo Harmonic SDF `<surface>` blocks in a non-destructive simulation Xacro/URDF overlay (`surgisuture_arm_sim.urdf.xacro` / `surgisuture_arm_sim.urdf`).
3. **Phase D:** Create modular `models/silicone_skin/` (configurable rectangular pad + distinct linear incision groove mesh + realistic skin visual/contact properties + future deformable-body hook).
4. **Phase E:** Create modular `models/surgical_needle/` (curved 3/8-circle surgical needle visual STL + multi-segment capsule/convex collision + stainless-steel mass/inertia + Gazebo Harmonic `DetachableJoint` grasp/release interface).
5. **Phase F:** Create `config/suture_targets.yaml` with world-frame `entry_point` (green), `exit_point` (red), and planned arc trajectory (blue) computed from the silicone pad placement inside the arm's verified workspace.
6. **Phase G–I:** Create `worlds/surgisuture_training.world.sdf`, reusable ROS 2 simulation nodes (`robot_spawner`, `silicone_model_spawner`, `needle_spawner`, `suture_target_publisher`, `needle_attachment_manager`, `suturing_mission_controller`, `contact_monitor`), and `launch/surgical_training.launch.py`.
7. **Phase J:** Execute automated verification suite covering Tests 1–14 (full structural, inertial, kinematic, self-collision, IK trajectory, and live ROS 2 node tests on this host, plus an automated `gz sim` runtime test runner for once `ros-jazzy-ros-gz` is installed) and generate the four reports in `reports/`.
