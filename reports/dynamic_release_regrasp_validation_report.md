# SURGISUTURE AI — Dynamic Needle Release, Regrasp & Suture Completion Validation Report

> **Scope & Safety Notice:** This experimental simulation is strictly limited to a **synthetic silicone training phantom** under human supervision and is not validated for biological or clinical surgical use.

---

## 1. Executive Summary

The SURGISUTURE AI suturing pipeline has been upgraded from single-grasp continuous penetration to a **physically consistent 12-substate dynamic needle release, emergence detection, exit-side regrasp, and curved extraction workflow** operating live inside **Gazebo Harmonic (DART 1 kHz) + 3D Tetrahedral FEM Co-Simulation** across both **Stage 09 (`EXECUTE_FIRST_SUTURE_PAIR`)** and **Stage 13 (`EXECUTE_NEXT_SUTURE_PAIR`)**.

| Metric | Pair 0 (`Stage 09`, `x = 335 mm`) | Pair 1 (`Stage 13`, `x = 365 mm`) |
|---|---|---|
| Substates completed | **12 / 12** (`NEEDLE_INSERTION` → `VERIFY_PAIR_COMPLETION`) | **12 / 12** (`NEEDLE_INSERTION` → `VERIFY_PAIR_COMPLETION`) |
| Emergence trigger (live FEM surface) | `emerged = 9.5 mm`, `embedded = 25.4 mm` | `emerged = 12.3 mm`, `embedded = 12.0 mm` |
| Physical release (`own = free`, gravity ON) | **Verified detached (`verified_free = True`)** | **Verified detached (`verified_free = True`)** |
| Needle stability while detached in silicone | **Drift `0.781 mm`**, **Rot `0.615 deg`** | **Drift `0.869 mm`**, **Rot `0.483 deg`** |
| Dynamic exit-side regrasp location | **`phi = +57.0 deg`** (`5.0 mm` back from sharp tip) | **`phi = +57.0 deg`** (`5.0 mm` back from sharp tip) |
| NEW vs INITIAL `T_tool0_to_needle` shift | **`13.96 mm` / `36.26 deg`** | **`12.64 mm` / `15.77 deg`** |
| Curved extraction using NEW transform | **`all_needle_extracted = True`**, `emb = 0.0 mm` | **`all_needle_extracted = True`**, `emb = 0.0 mm` |
| Full 15-stage mission outcome | **`MISSION_COMPLETE` in `127.71 s`**, `0` errors, `16` episodes (`obs_dim = 27`), peak FEM force **`1.467 N`**, max 3D silicone deformation **`0.814 mm`**, peak incision opening **`1.216 mm`** |

---

## 2. Audit Findings & Physical Coupling Upgrade (Section 3 & Section 6)

### Root Limitation Identified Before Implementation
In the prior co-simulation, Gazebo Harmonic owned only the rigid `70 mm` fixture base (`model_cosim.sdf`) while the 3D FEM node published reaction wrenches passively to ROS 2 without applying physical tissue-support forces back onto `surgical_needle::needle_link` in Gazebo. Detaching the needle mid-bite under `-9.81 m/s²` gravity (`m*g = 0.049 N`) without bidirectional FEM-to-Gazebo support would cause the needle to immediately fall onto the `70 mm` fixture. Furthermore, a `25–30 Hz` Python wrench loop has a `~33 ms` ZOH delay that is numerically unstable for a `5.0 g` (`I ≈ 9.8e-7 kg·m²`) surgical needle.

### Solution Implemented: 1 kHz Bidirectional FEM-Coupled Gazebo System Plugin
- **Plugin:** `src/surgisuture_simulation/plugins/silicone_tissue_support_system.cpp` (`libsurgisuture_silicone_tissue_support.so`, loaded in `worlds/surgisuture_training.world.sdf`).
- **Physics integrity:**
  - Gravity (`0, 0, -9.81 m/s²`) and all Gazebo DART collisions remain **100% enabled**.
  - The needle is **never frozen (`<static>` remains `false`)**, **never teleported**, and **never attached to a fake static joint**.
  - `silicone_fem_cosim_node.py` continuously streams `/cosim/gz/tissue_support_state` (live local deformed FEM surface height `z_surf`, stiffness/damping parameters, and active embedded flag) to the plugin via `ros_gz_bridge`.
  - On every `1000 Hz` DART `PreUpdate` step, the plugin independently samples 9 points along the `R = 16 mm`, `150°` needle arc. In free space (`embedded_pts < 2` or FEM inactive), **zero wrench is applied** (gravity acts unimpeded). When embedded in silicone, it applies an elastoplastic Kelvin–Voigt viscoelastic tissue-channel retention wrench at the exact needle CoM (`[0, -2.64, -12.39] mm`) via `Link::AddWorldWrench`, yielding smoothly during gripper driving/pulling and holding the released needle in true physical gravity equilibrium (`0.78–0.87 mm` elastic sag, `0.48–0.62°` rotation).

---

## 3. FEM-Aware Emergence Detection & Dynamic Regrasp Architecture (Sections 4, 5, 7, 8, 9)

1. **Deformable-Surface Emergence Detection (`silicone_fem_engine.py`, `silicone_fem_cosim_node.py`, `deformable_silicone_fem.yaml`):**
   - Evaluates `local_deformed_surface_z(x, y)` directly from the live deformed top-surface FEM nodes (never relying solely on the nominal `80 mm` plane).
   - Evaluates 151 arc points on the live Gazebo needle pose to compute `tip_above_deformed_surface_mm`, contiguous exit-side `emerged_exit_arc_mm`, `embedded_arc_mm`, `tissue_support_stable`, `all_needle_extracted`, and the optimal `candidate_regrasp_xyz_m / tangent / phi_deg` (`>= 4.8 mm` back from the sharp tip, `>= 2.5 mm` above the deformed surface).
   - Emergence triggers **purely from live physical geometry**, immediately stopping the insertion trajectory rather than relying on elapsed time or fixed waypoint index.

2. **12-Substate Deterministic Release & Regrasp State Machine (`suturing_mission_controller.py`):**
   - Integrated into both `Stage 09` and `Stage 13`:
     1. `NEEDLE_INSERTION`
     2. `NEEDLE_ROTATION` (event-driven halt on live emergence)
     3. `DETECT_TIP_EMERGENCE`
     4. `VERIFY_REGRASP_FEASIBILITY` (verifies collision-free exit regrasp, zero-twist retraction, singularity margin `sigma_min >= 0.010`, and active 1 kHz tissue support BEFORE opening the gripper)
     5. `RELEASE_NEEDLE` (opens jaws clear of wire, detaches Gazebo `DetachableJoint`, confirms `verified_free == True`, monitors gravity settling `< 4.5 mm / < 12°`)
     6. `RETRACT_GRIPPER` (zero-twist longitudinal pull-back along `-tool0_x` via `solve_ik_linear_retract` so open jaws slide off the curved needle without disturbing it)
     7. `PLAN_REGRASP` (re-reads LIVE post-release needle pose & emergence state; plans collision-free transfer, zero-twist longitudinal pre-grasp, and tangent-aligned final grasp)
     8. `APPROACH_EXIT_SIDE` (executes `q_transfer -> q_pregrasp -> q_grasp` while continuously monitoring released needle stability)
     9. `REGRASP_NEEDLE` (verifies live alignment `<= 6.0 mm`, closes jaws, reattaches Gazebo `DetachableJoint` at the NEW live relative pose)
     10. `VERIFY_GRASP` (confirms single-constraint attachment, zero needle jump across reattach, and explicitly verifies `transform_difference(T_init, T_new) >= 5.0 mm`)
     11. `PULL_NEEDLE_THROUGH` (plans & executes curved extraction around the needle's live curvature plane normal using **live needle pose + NEW `T_tool0_to_needle_new`** while maintaining FEM interaction & fixture clearance)
     12. `VERIFY_PAIR_COMPLETION` (verifies `all_needle_extracted == True`, `embedded_arc_mm < 1.5 mm`, and `verified_gripper_grasp == True`).

3. **Safety & Joint-Limit Hardening (`kinematics.py`):**
   - Enforced safe software IK bounds (`IK_LOWER = JOINT_LOWER + 0.08`, `IK_UPPER = JOINT_UPPER - 0.12`, capping `joint_5 <= 1.45 rad`) so no joint ever latches onto a Gazebo DART mechanical hard stop during transfer or extraction.
   - Updated Stage 11 (`REPOSITION_NEEDLE`) and Stage 14 (`DEPOSIT_NEEDLE`) to use the live dynamic `T_tool0_to_needle` transform (`solve_ik_seat_needle_pose`) and dynamically re-grasp the swage side from the live Zone D needle pose before Pair 1.

---

## 4. Live Telemetry Verification

![Live Dynamic Needle Release, Regrasp & Curved Extraction Telemetry](dynamic_regrasp_validation.png)

- **All 5 FEM regimes observed live:** `FREE_SPACE`, `SURFACE_INDENTATION`, `PENETRATION_AND_TRAVERSAL`, `EXIT_BREAKTHROUGH`, and `SHAFT_TRAVERSAL_AND_EXTRACTION`.
- **Recorded dataset (`datasets/surgisuture_episodes/mission_001/`):** `16` LeRobot-v2 FEM stage episodes (`obs_dim = 27`, `gripper_has_position_sensor = false`, `gripper_measured_position = null`).

---

## 5. Remaining Limitations (Honest Assessment)

1. **Provisional Elastomer Constants:** Tissue-channel stiffness (`k_trans = 180 N/m`, `k_rot = 0.065 N·m/rad`, `f_slide_yield = 0.14 N`) and silicone FEM parameters (`E = 30 kPa`, `nu = 0.38`, `F_puncture = 1.40 N`) are provisional Shore 00-30 soft-silicone values configured in `config/deformable_silicone_fem.yaml` and must be calibrated against load-cell tests on the physical pad.
2. **Channel-Support Coupling vs. Full Volumetric Contact Mesh:** The 1 kHz Gazebo plugin provides real-time elastoplastic tissue-channel retention coupled to the live 3D tetrahedral FEM surface and embedded arc length, while the 3D FEM node computes full volumetric nodal displacements and reaction forces at 25 Hz. It does not yet model nonlinear large-strain tearing or suture filament tension/knotting.
3. **Gripper Sensor Fidelity:** The real MG996R 360° gripper lacks an encoder; dataset records maintain `gripper_measured_position = null`.
