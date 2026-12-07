# SURGISUTURE AI — Phase 1 Root Cause Analysis: Empty-Space Suturing & Physical Interaction Audit

**Date:** 2026-12-07  
**Workspace:** `/home/team/surgisuture_ws`  
**Scope:** Geometric, kinematic, collision, and physics-engine audit prior to introducing deformable FEM co-simulation.

---

## 1. Coordinate Frames & Reference Verification

| Element | Frame / Coordinates (`world` = `base_link`) | Verification Status |
|---|---|---|
| Robot Base | `base_link` at `(0.000, 0.000, 0.000) m`, `+Z` up | Verified (`0.0006 mm` FK error vs STEP) |
| Silicone Pad Top Surface | `silicone_frame` at `(0.350, -0.030, 0.080) m`, pad `165.56 × 116.75 × 10.0 mm` on `70 mm` fixture | Verified (`x ∈ [0.2672, 0.4328]`, `y ∈ [-0.0884, +0.0284]`, `z ∈ [0.070, 0.080]`) |
| Linear Incision | `incision_frame` along `X` at `y = -0.030 m`, `x ∈ [0.310, 0.390] m`, groove `80 × 3.0 × 3.5 mm` | Verified |
| Pair 0 Entry / Exit Targets | Entry `(0.335, -0.040, 0.080) m`, Exit `(0.335, -0.020, 0.080) m` | Verified on opposite sides of incision (`±10 mm` in `Y`) on surface `z = 0.080 m` |
| Pair 1 Entry / Exit Targets | Entry `(0.355, -0.040, 0.080) m`, Exit `(0.355, -0.020, 0.080) m` | Verified on silicone surface `z = 0.080 m` |
| Needle Holder (Zone B) | `needle_holder_frame` at `(0.310, +0.165, 0.000) m`, needle arc center at `z = 0.106 m` | Verified (stable lock, `0.0 mm` drift) |

---

## 2. Quantitative Audit: Why the Robot Sutures in Empty Space

Inspecting `kinematics.py`, `suturing_mission_controller.py`, and live Gazebo Harmonic telemetry (`task-464`) proves that the robot is moving in empty space above the silicone due to **four compounding causes** — **three geometric/trajectory errors AND one fundamental Gazebo physics limitation**:

### Measured Needle-to-Silicone Gaps During `EXECUTE_FIRST_SUTURE_PAIR`

| Stage 9 Waypoint | Commanded `tool0` XYZ (m) | Actual Needle Center (m) | Lowest Needle Arc Point (m) | **Arc Gap Above Silicone (`z=0.080`)** | Actual Sharp Tip Point (m) | **Tip Gap Above Silicone (`z=0.080`)** |
|---|---|---|---|---:|---|---:|
| Entry (`+9 mm` offset) | `[0.3330, -0.0485, 0.0964]` | `[0.3429, -0.0375, 0.1027]` | `[0.3382, -0.0340, 0.0878]` | **`+7.81 mm` (empty air)** | `[0.3469, -0.0248, 0.0940]` | **`+14.01 mm` (empty air)** |
| Mid (`+11 mm` offset) | `[0.3319, -0.0391, 0.0973]` | `[0.3429, -0.0303, 0.1049]` | `[0.3373, -0.0265, 0.0904]` | **`+10.41 mm` (empty air)** | `[0.3487, -0.0171, 0.0979]` | **`+17.86 mm` (empty air)** |
| Exit (`+9 mm` offset) | `[0.3305, -0.0293, 0.0939]` | `[0.3421, -0.0230, 0.1030]` | `[0.3367, -0.0178, 0.0889]` | **`+8.86 mm` (empty air)** | `[0.3497, -0.0099, 0.0980]` | **`+18.02 mm` (empty air)** |

### Root Cause Breakdown

1. **Root Cause 1 — Wrong Controlled Point (`arc bottom` instead of `sharp tip`) & Missing Tip Orientation:**
   - `solve_ik_needle()` tracks a single fixed point `NEEDLE_BOTTOM_IN_TOOL0` (`[+6.66, +9.13, -1.88] mm`) computed at Zone B's `pitch = 0.35 rad`, NOT the **actual sharp needle tip** `T_tool0_to_needle @ [0, +0.0156, -0.0035, 1]`.
   - Because the curved needle (`R = 16 mm`) is grasped at `phi = -42°` with `roll = 0`, when pitched down to `52°` over Zone C its **sharp tip points upward** at `z = +0.0940..0.0980 m` (`14–18 mm` above the silicone) and sits `15.2 mm` off in `Y` (already past the incision line `y = -0.030` at Entry!).
   - To properly pierce Entry `(y = -0.040)` and emerge at Exit `(y = -0.020)`, the wrist must roll so the sharp tip enters **downward** at Entry, follows a circular **needle-driver bite rotation** around the needle's center of curvature (`z_tip` arcing down into the `10 mm` silicone depth `z ≈ 0.075 m`), and exits upward at `(y = -0.020, z = 0.080)`.

2. **Root Cause 2 — Artificial `+9 mm / +11 mm` Vertical Safety Offsets:**
   - In `suturing_mission_controller.py` lines 387–389, `+0.009 m` and `+0.011 m` vertical Z offsets were added to `p_in`, `p_mid`, `p_out` solely to prevent the rigid needle capsules from jamming into Gazebo's rigid silicone `<box>` collision geometry. This directly forced the needle `+7.8` to `+10.4 mm` into empty air.

3. **Root Cause 3 — Gripper-to-Needle Transform Rotation Mismatch Across Zones:**
   - Grasping in Zone B (`J1 = +31°`, `pitch = +20°`) locks the needle to `link_6` with a `31°` yaw skew relative to Zone C (`J1 ≈ 0°`). Because `solve_ik_needle` did not account for the full 3D rotation `T_tool0_to_needle` (`R` + `t`), the needle plane was skewed ~`31°` relative to the perpendicular suturing plane (`Y-Z`), shifting the tip by `+11.9 mm` in `X` and `+15.2 mm` in `Y`.

4. **Root Cause 4 — Gazebo Harmonic DART Physics Engine Limitation (Fundamental):**
   - Even after fixing Causes 1–3 so the sharp tip reaches exact Entry `(0.335, -0.040, 0.080)` with exact downward pierce angle, **Gazebo Harmonic (`gz-sim 8` + `dartsim`) is strictly a rigid-body engine**.
   - As proven experimentally in `task-449`, commanding the rigid needle `2.3 mm` below `z = 0.080 m` immediately triggers DART rigid contact blocking and stalls the joint controller — there is **no volumetric elasticity, no surface indentation, no puncture threshold, no internal tissue cutting/sliding friction, and no wound deformation** in Gazebo Harmonic alone.

---

## 3. Required Sequence of Fixes
1. **Fix geometric & kinematic errors first (Phase 1B):**
   - Store and use the exact 4×4 rigid transform `T_tool0_to_needle` captured at Zone B grasp.
   - Add a dedicated `needle_tip_frame` TF and `solve_ik_needle_tip(target_tip_xyz, target_tip_tangent, ...)` so the **actual sharp tip** lands on `ENTRY_POINT (0.335, -0.040, 0.080)` with downward piercing tangent, executes a true circular center-of-curvature bite arc, and emerges at `EXIT_POINT (0.335, -0.020, 0.080)` with `< 1 mm` geometric error.
2. **Introduce a real 3D Volumetric FEM Deformable Silicone & Needle-Tissue Interaction Model (Phases 2–4)** — detailed in `reports/gazebo_sofa_feasibility_report.md`.
