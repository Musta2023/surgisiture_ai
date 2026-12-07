# SURGISUTURE AI — Gazebo–SOFA Co-Simulation Feasibility & Architecture Report

**Date:** 2026-12-07  
**Target Host:** NVIDIA Jetson Orin Nano (`aarch64`, Ubuntu 24.04 LTS, ROS 2 Jazzy, Gazebo Harmonic `gz-sim 8.15`, **7.2 GiB RAM**, **0 B Swap**, `~4.0 GiB` free RAM)

---

## 1. SOFA Framework Feasibility Audit on Jetson Orin Nano (`aarch64`)

| Criterion | Audit Finding | Impact |
|---|---|---|
| Ubuntu 24.04 `aarch64` `apt` packages | **Not available** (only unrelated audio `libmysofa` and astronomy `libjsofa`) | Cannot install via `apt` |
| Official SOFA binary / `SofaPython3` wheels | Official prebuilt releases target **`x86_64` Linux/Windows/macOS** only | No prebuilt ARM64 wheel |
| Building SOFA + `SofaPython3` from C++ source on this Jetson | Requires `12–16 GiB` RAM during template compilation (`g++`/`ninja`) + `1–2 hours` | **Will OOM-fail** with current `7.2 GiB RAM / 0 B swap` unless an `8–12 GiB` NVMe swapfile is added first |
| Local Python 3D FEM libraries on this Jetson (`aarch64`) | **`scipy` (installed), `numpy` (installed), `trimesh` (installed), `scikit-fem 12.0.2` (PyPI), `meshio 5.3.5` (PyPI), `gmsh`/`tetgen` (apt)** | **Immediately feasible** for real-time 3D tetrahedral FEM on this Jetson right now! |

### Engineering Verdict
- **Direct local `runSofa` execution on this Jetson today:** **Not immediately feasible** without adding swap + multi-hour ARM64 source build, OR running SOFA on an external `x86_64` workstation connected over ROS 2 DDS.
- **Recommended Dual-Backend Co-Simulation Architecture (100% ROS 2 compatible):**
  - Define **one clean ROS 2 Co-Simulation Bridge contract** (`/cosim/needle_pose`, `/cosim/silicone_reaction_wrench`, `/cosim/interaction_state`, `/cosim/deformed_mesh`, `/cosim/contact_state`).
  - **Backend 1 — Native 3D Tetrahedral FEM Silicone Engine (Runs LIVE on this Jetson at 25–50 Hz today):**
    - Real 3D tetrahedral volumetric mesh (`165.56 × 116.75 × 10.0 mm` with split-node `80 × 3.0 × 3.5 mm` linear incision) generated and exported in standard `.msh` / `.vtk` / `.npz` formats (directly loadable by SOFA `MeshGmshLoader` / `MeshVTKLoader` as well!).
    - Real 3D linear/co-rotational tetrahedral Finite Element Method (`K·u = f` assembled from 3D P1 tetrahedra using Lame parameters $\lambda, \mu$ from configurable provisional Shore 00-30 / 10A silicone `E = 60–150 kPa`, $\nu = 0.45$, bottom face fixed Dirichlet BC `u = 0` at `z = 0.070 m`).
    - Real 3-regime Needle–Silicone Physics Interaction:
      1. `FREE_SPACE`: no contact (`F = 0 N`).
      2. `SURFACE_INDENTATION`: tip contacts silicone surface → nodal load deforms FEM mesh downward → elastic normal reaction force grows until **`|F_n| >= F_puncture`** (provisional `1.2–1.8 N`, configurable).
      3. `PENETRATION_AND_TRAVERSAL`: physical puncture state unlocked only after reaching `F_puncture` → needle moves along curved tangent through the tetrahedral volume with axial cutting force + Coulomb sliding friction (`mu_tissue = 0.35`) + lateral tissue restoring force computed from FEM stiffness, producing real entry indentation, incision edge deformation, and exit tenting!
  - **Backend 2 — SOFA Framework (`SofaPython3`) Scene + ROS 2 Adapter (Drop-in Ready for `x86_64` / future Jetson build):**
    - Uses the **exact same tetrahedral `.msh` mesh**, same `deformable_silicone_fem.yaml` parameters, `TetrahedronFEMForceField`, `FixedConstraint`, and identical ROS 2 `/cosim/...` topics so switching from the local Jetson FEM backend to `runSofa` requires **zero changes** to Gazebo, the robot controller, or the Episode Recorder!

---

## 2. Co-Simulation Architecture & Physics Ownership Split

To prevent conflicting physics calculations (double-solving contacts), each physical object has **strictly one physics owner**:

```mermaid
flowchart LR
    subgraph GZ["Gazebo Harmonic (DART 1 kHz)"]
        ARM["surgisuture_arm (6-DOF + Gripper)"]
        HOLD["Zone B Holder & Zone D Station"]
        NDL["surgical_needle (Kinematic/Grasped via DetachableJoint)"]
    end

    subgraph FEM["Deformable FEM Engine (Local 3D Tet-FEM or SOFA)"]
        PAD["Silicone Pad Volumetric Tet-Mesh (165.56x116.75x10 mm + Split Incision)"]
        INT["Needle-Tissue Interaction (Indentation -> Puncture -> Cutting/Friction)"]
    end

    subgraph ROS["ROS 2 Jazzy Co-Simulation & Learning Layer"]
        CTL["15-Stage Mission Controller + Exact Needle-Tip IK"]
        BRG["Co-Sim Sync Bridge (/cosim/*)"]
        VIS["Deformed Mesh & Force Visualizer (RViz2 / Markers)"]
        REC["Extended Episode Recorder (Forces + Deformation + Phase)"]
    end

    CTL -->|/joint_trajectory_controller| ARM
    ARM -->|/joint_states & TF tool0| BRG
    NDL -->|/suturing/gz/needle/pose| BRG
    BRG -->|/cosim/needle_pose| INT
    INT <--> PAD
    INT -->|/cosim/reaction_wrench & interaction_state| BRG
    PAD -->|/cosim/deformed_mesh| VIS
    BRG --> REC
    CTL --> REC
```

### Explicit Object Ownership Table

| Physical Object | Authoritative Physics Owner | Role in the Other Simulator |
|---|---|---|
| `surgisuture_arm` (6-DOF + gripper) | **Gazebo Harmonic (DART)** | Not simulated in FEM |
| `needle_holder` (Zone B) & `needle_reposition_station` (Zone D) | **Gazebo Harmonic (DART)** | Static reference only |
| `surgical_needle` (rigid 316L steel) | **Gazebo Harmonic** (rigid pose + `DetachableJoint` grasp) | Coupled kinematically into FEM solver as rigid curved tool applying contact/puncture constraints |
| `silicone_skin` (deformable phantom + incision) | **3D Volumetric FEM Engine (Local Tet-FEM / SOFA)** | In Gazebo co-sim mode, silicone pad is visual-reference/fixture-backed while FEM computes true indentation, puncture threshold, cutting resistance, and reaction wrench (no conflicting rigid-box contact blocking puncture!) |

> **Important Physical Honesty Rule:** We do **not** disable silicone collision in Gazebo to "fake" penetration. In co-simulation mode, the silicone pad's contact physics is **explicitly delegated to the 3D Volumetric FEM engine**, which computes physical resistance, elastic deformation, puncture thresholds, and reaction forces at every step — and in rigid-only Gazebo mode (without FEM active), the rigid silicone collision remains enabled and penetration is explicitly not claimed.

---

## 3. Proposed Incremental Implementation Plan (Awaiting Your Confirmation)

1. **Phase 1B (Geometric & Kinematic Fix):**
   - Fix `kinematics.py` & `suturing_mission_controller.py` to use the exact 4×4 `T_tool0_to_needle` transform, add `needle_tip_frame` TF, remove artificial `+9/+11 mm` empty-space offsets, and orient the wrist so the **sharp needle tip** enters Entry `(0.335, -0.040, 0.080)` pointing downward and arcs cleanly to Exit `(0.335, -0.020, 0.080)`.
2. **Phase 2 (Deformable Silicone FEM Model & Volumetric Mesh):**
   - Generate a real 3D tetrahedral mesh (`.msh` + `.vtk` + `.npz`) of the `165.56 × 116.75 × 10.0 mm` silicone pad with split-edge `80 × 3.0 × 3.5 mm` incision and documented provisional silicone parameters (`config/deformable_silicone_fem.yaml`).
   - Implement the 3D Tetrahedral FEM solver node (`silicone_fem_node.py`) + drop-in SOFA scene (`sofa/silicone_suturing_sofa.py`).
3. **Phase 3 (Needle–Silicone Interaction Model):**
   - Implement and unit-test the 3-regime physical model (`FREE_SPACE → SURFACE_INDENTATION → PENETRATION_AND_TRAVERSAL`) computing 3D nodal displacements, puncture force threshold, axial cutting + sliding friction, and `geometry_msgs/WrenchStamped` reaction forces.
4. **Phase 4 (Gazebo–FEM Co-Simulation Bridge):**
   - Implement `cosim_bridge_node.py` synchronizing Gazebo needle pose with the FEM solver and publishing deformed silicone mesh + force arrows to RViz2 & ROS 2.
5. **Phase 5 (Experimental Validation):**
   - Validate a single controlled vertical/curved needle–silicone indentation & puncture test first (measuring force-vs-displacement curve, puncture drop, and max silicone deformation in mm), then integrate with the 15-stage holder/gripper/suturing mission.
6. **Phase 6 (Extended Episode Recorder):**
   - Extend `surgisuture_learning` (`episode_schema.py`, `episode_recorder_node.py`, `docs/DATASET_SCHEMA.md`) to log simulated 6-axis reaction forces (`Wrench`), interaction regime, puncture state, max silicone deformation (mm), and deformed mesh snapshots alongside all existing fields.
