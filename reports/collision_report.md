# SURGISUTURE AI — Collision & Self-Collision Report

**Date:** 2026-12-05  
**Tests Covered:** Test 5 (Self-Collision), Collision Geometry Audit & Repair

---

## 1. Collision Mesh Audit & Watertightness Repair

During Phase A, `meshes/collision/link_6.stl` (`2039` faces) was detected as **non-watertight**. It was regenerated using a guaranteed-simplicial convex hull (`QHull QJ Pp`), bringing all 9 collision meshes to **100% watertight**:

| Link Collision Mesh | Face Count | Watertight | Independent From Visual |
|---|---:|:---:|:---:|
| `meshes/collision/base_link.stl` | 1804 | YES | YES |
| `meshes/collision/link_1.stl` | 1106 | YES | YES |
| `meshes/collision/link_2.stl` | 1394 | YES | YES |
| `meshes/collision/link_3.stl` | 1336 | YES | YES |
| `meshes/collision/link_4.stl` | 1132 | YES | YES |
| `meshes/collision/link_5.stl` | 1422 | YES | YES |
| `meshes/collision/link_6.stl` (repaired) | 1258 | YES | YES |
| `meshes/collision/gripper_left_finger_link.stl` | 72 | YES | YES |
| `meshes/collision/gripper_right_finger_link.stl` | 72 | YES | YES |

---

## 2. Self-Collision Configuration in Gazebo Harmonic

- **Non-adjacent links:** `<self_collide>true</self_collide>` is explicitly enabled on all 9 links in `surgisuture_gazebo.xacro` and `surgisuture_arm_sim.urdf`. Self-collision is **NOT** globally disabled.
- **Adjacent parent-child links:** Mechanically nested bearing cartridges (`link_1↔link_2`, `link_2↔link_3`, `link_4↔link_5`) and gripper guide slides (`link_6↔gripper_*`) are automatically excluded by Gazebo Harmonic / DART because they are connected by URDF joints.
- **Sibling gripper jaws:** `gripper_left_finger_link` (`0x02`) and `gripper_right_finger_link` (`0x04`) use isolated `collide_bitmask` values so they do not generate spurious jaw-to-jaw contact forces at closed position `q = 0`, while remaining fully collidable with the surgical needle (`0xFF`) and silicone pad (`0xFF`).

---

## 3. Quantitative Trajectory Self-Collision Verification (Test 5 — PASS)

During initial testing with the silicone pad placed at `x = 0.310 m`, exact convex-hull clearance checking caught a **`+9.30 mm` non-adjacent penetration** between `link_1` and `link_4` at waypoint `EXIT_SURFACE_REACHED` (step 51).

**Corrective Action Taken:** Relocated the silicone pad center `40 mm` forward along `+X` to `x = 0.350 m` (in `silicone_skin.yaml`, `suture_targets.yaml`, and `surgisuture_training.world.sdf`) so the elbow stays comfortably extended (`joint_3 ∈ [0.62, 0.79] rad`).

### Post-Fix Clearance Results (All 61 Interpolated Suturing Steps + Zero Pose + CAD Pose)

| Configuration Tested | Non-Adjacent Link Pairs Interpenetrating | Minimum Non-Adjacent Clearance | Closest Pair | Result |
|---|---:|---:|---|---|
| Canonical Zero Pose (`q = 0`) | 0 | > 20.0 mm | — | **PASS** |
| CAD Assembly Pose (`q_cad`) | 0 | 11.10 mm | `link_3 ↔ link_5` | **PASS** |
| Full 61-step Suturing Trajectory (`x = 0.350 m`) | 0 | **11.05 mm** | `link_3 ↔ link_5` (step 51) | **PASS** |
