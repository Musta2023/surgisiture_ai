# SURGISUTURE AI — 4-DOF Kinematics, 6×4 Spatial Jacobian & Workspace Feasibility Report

- **Document ID**: `4DOF_KINEMATICS_REPORT.md`
- **Project**: SURGISUTURE AI
- **Responsible Engineer**: Mustapha Laaraj
- **Authoritative Implementation**: [`src/surgisuture_simulation/surgisuture_simulation/kinematics.py`](../../src/surgisuture_ws/src/surgisuture_simulation/surgisuture_simulation/kinematics.py)
- **Analysis Script & Data**: [`scripts/analyze_4dof_workspace.py`](../../scripts/analyze_4dof_workspace.py) → [`reports/4dof_migration/workspace_analysis.json`](../../reports/4dof_migration/workspace_analysis.json)
- **Unit Test Suite**: [`src/surgisuture_simulation/test/test_kinematics_4dof.py`](../../src/surgisuture_simulation/test/test_kinematics_4dof.py) (**6/6 PASSED**)

---

## 1. Exact 4-DOF Forward Kinematics

Canonical arm joint vector (radians):

$$\mathbf{q} = [q_1,\; q_2,\; q_3,\; q_6]^T \in \mathbb{R}^4$$

Link geometry extracted directly from `SURGISUTURE_Assemblage_V2.step` (with provisional coaxial mount `j6_adapter_length_m = L_ad = 0.0 m`, parameterized for future mechanical adapter):

| Parameter | Symbol | Value (m) | Physical Meaning |
|---|---|---|---|
| Base height | $d_1$ (`J1_Z`) | `0.135000` | `base_link → joint_1` along $+Z$ |
| Upper arm length | $L_2$ (`L2_UPPER`) | `0.150000` | `link_2 → joint_3` along $+Z$ |
| Shoulder/elbow lateral offset | $y_3$ (`J3_Y_OFF`) | `-0.060000` | `link_2 → joint_3` along $Y$ |
| Forearm to J6 flange | $L_{36}$ (`L3_TO_J6`) | `0.122575` | `link_3` distal coaxial X-flange |
| Provisional J6 adapter | $L_{\text{ad}}$ | `0.000000` | Parameterized (`cad_geometry_validated: false`) |
| J6 to TCP (`tool0`) | $L_{\text{tcp}}$ (`J6_TO_TCP`) | `0.122220` | `link_6 → tool0` along $+X$ |
| Effective forearm + TCP | $L_{\text{eff}}$ | `0.244795` | $L_{36} + L_{\text{ad}} + L_{\text{tcp}}$ |

Homogeneous chain:

$$T_{\text{base}}^{\text{tool0}}(\mathbf{q}) = T_z(d_1) R_z(q_1) \, R_y(q_2) \, T_{y,z}(y_3, L_2) R_y(q_3) \, T_x(L_{36} + L_{\text{ad}}) R_x(q_6) \, T_x(L_{\text{tcp}})$$

In the rotated base frame (`q_1 = 0`), the TCP position $(x_p, y_p, z_p)$ and downward approach pitch $\theta_{\text{pitch}}$ are:

$$x_p = L_2 \sin(q_2) + L_{\text{eff}} \cos(q_2 + q_3), \qquad y_p = y_3 = -0.060\,\text{m}, \qquad z_p = d_1 + L_2 \cos(q_2) - L_{\text{eff}} \sin(q_2 + q_3)$$

$$\theta_{\text{pitch}} = \operatorname{atan2}\!\left(-R_{31}, \sqrt{R_{11}^2 + R_{21}^2}\right) = q_2 + q_3$$

**Key Fundamental Consequence of Removing `J4` and `J5`**:
- `J6` rotates strictly around the coaxial `tool0` $+X$ axis, leaving TCP position $(X, Y, Z)$ and downward pitch $\theta_{\text{pitch}} = q_2 + q_3$ completely invariant.
- Therefore, the 4-DOF arm independently controls **4 task coordinates**: $(X, Y, Z, \text{roll}_{J6})$.
- For any target $(X, Y, Z)$, the TCP pitch $\theta_{\text{pitch}}$ is **geometrically coupled** to $(r, z)$ (up to at most two discrete branches: elbow-up vs. elbow-down). Arbitrary 6-DOF Cartesian orientations cannot be achieved.

---

## 2. Exact `6 × 4` Spatial TCP Jacobian & Singularities

The analytic spatial Jacobian $J(\mathbf{q}) \in \mathbb{R}^{6 \times 4}$ maps joint velocities $\dot{\mathbf{q}} = [\dot{q}_1, \dot{q}_2, \dot{q}_3, \dot{q}_6]^T$ to the spatial twist $[\mathbf{v}_{\text{tcp}}; \boldsymbol{\omega}_{\text{tcp}}]^T$ in `base_link`:

$$J(\mathbf{q}) = \begin{bmatrix} \hat{\mathbf{z}}_1 \times (\mathbf{p}_{\text{tcp}} - \mathbf{o}_1) & \hat{\mathbf{y}}_2 \times (\mathbf{p}_{\text{tcp}} - \mathbf{o}_2) & \hat{\mathbf{y}}_3 \times (\mathbf{p}_{\text{tcp}} - \mathbf{o}_3) & \mathbf{0}_{3 \times 1} \\ \hat{\mathbf{z}}_1 & \hat{\mathbf{y}}_2 & \hat{\mathbf{y}}_3 & \hat{\mathbf{x}}_6 \end{bmatrix} \in \mathbb{R}^{6 \times 4}$$

- Column 4 of $J_v$ is identically $\mathbf{0}$ because `joint_6` is coaxial with `tool0`.
- Verified numerically against central finite differences to $< 10^{-6}$ across all 6 rows and 4 columns (`test_spatial_jacobian_is_6x4_and_matches_finite_differences`).
- **Singularities**:
  1. **Elbow full-extension / folding boundary**: $q_3 = -\pi/2$ (outer reach $L_2 + L_{\text{eff}} = 394.8\,\text{mm}$ from shoulder) or $q_3 = +\pi/2$ (inner boundary $|L_{\text{eff}} - L_2| = 94.8\,\text{mm}$), where $\sigma_{\min}(J_v) \to 0$.
  2. **Shoulder lateral dead cylinder**: $r_{xy} = \sqrt{x^2 + y^2} < |y_3| = 60.0\,\text{mm}$ (geometrically unreachable due to `J3_Y_OFF = -0.060 m`).

---

## 3. Task-Constrained 4-DOF Inverse Kinematics

`solve_ik_4dof_task_constrained(...)` implements:
1. Exact closed-form analytical branch enumeration solving $q_1$ (with $-60\,\text{mm}$ offset), $q_3$ (elbow-up and elbow-down), $q_2$, and $q_6 = \text{roll}_{\text{des}}$ (zero local-minima failures).
2. Strict verification of joint limits, `link_6` / `tool0` vertical collision floors, manipulability threshold ($\sigma_{\min,\text{pos}} \ge 0.010\,\text{m/rad}$), and optional maximum pitch deviation.
3. **Explicit failure reporting**: unreachable, out-of-limit, singular, or pitch-infeasible poses return `(None, {'feasible': False, 'reason': ...})` instead of silently forcing invalid trajectories.

---

## 4. Workspace & Reachability Comparison (6-DOF vs. 4-DOF)

| Metric | Legacy 6-DOF | Migrated 4-DOF (`L_ad = 0`) | Change |
|---|---|---|---|
| Max 3D reach from shoulder | `570.80 mm` | **`394.80 mm`** | **`-176.00 mm`** |
| Max horizontal radius from base Z | `573.95 mm` | **`399.33 mm`** | `-174.62 mm` |
| Reachable $X$ on silicone centerline ($Y=-30\,\text{mm}, Z=80\,\text{mm}$) | `~100..565 mm` | **`95.0..390.0 mm`** | Compacted inward |
| Safe elevated HOME `q` (rad) | `[0, -0.457, 0.658, 0, 0.042, 0]` | **`[0.0, -0.250, 0.600, 0.0]`** | 4-DOF |
| HOME `tool0` XYZ (m) | `[0.340, -0.030, 0.160]` | **`[0.1928, -0.0600, 0.1964]`** | Clear of all zones |
| HOME `link_6` Z / pitch / $\sigma_{\min,\text{pos}}$ | — | **`238.3 mm` / `+20.05°` / `0.0948`** | High dexterity |

### Reachable Workspace & Coupled Pitch Visualizations

![4-DOF Reachable X-Z and X-Y Workspace Maps](../../reports/4dof_migration/fig_4dof_workspace_xz_xy.png)

![4-DOF Coupled Pitch, Wrist Clearance, and Manipulability vs Radial Distance](../../reports/4dof_migration/fig_4dof_pitch_manipulability.png)

### Workstation Zone Reachability Comparison

| Target Point | Legacy 6-DOF Layout (Coupled Pitch / `link_6` Z / $\sigma_{\min}$) | Proposed Compact 4-DOF Layout (Coupled Pitch / `link_6` Z / $\sigma_{\min}$) |
|---|---|---|
| Zone B Holder Grasp | `X=310, Y=161 mm`: `+29.09°` / `150.0 mm` / `0.0742` | `X=215, Y=111 mm`: **`+46.87°`** / **`179.8 mm`** / **`0.1028`** |
| Zone C Pair 0 Entry (`Z=80 mm`) | `X=335 mm`: `+33.27°` / `147.1 mm` / `0.0804` | `X=215 mm`: **`+51.94°`** / **`176.2 mm`** / **`0.1004`** |
| Zone C Pair 1 Entry (`Z=80 mm`) | `X=355 mm`: `+28.40°` / `138.1 mm` / `0.0674` | `X=235 mm`: **`+49.63°`** / **`173.1 mm`** / **`0.1028`** |
| Zone C Pair 2 Entry (`Z=80 mm`) | `X=375 mm`: `+22.03°` / `125.9 mm` / `0.0480` (near extension!) | `X=255 mm`: **`+47.03°`** / **`169.4 mm`** / **`0.1030`** |
| Zone D Reposition | `X=280, Y=-199 mm`: `+30.42°` / `152.4 mm` / `0.0777` | `X=200, Y=-159 mm`: **`+45.22°`** / **`177.3 mm`** / **`0.1031`** |

---

## 5. 13-Stage Simulated Suturing Mission Feasibility Audit

Evaluated programmatically via `scripts/analyze_4dof_workspace.py` using exact 4-DOF kinematics and strict collision/orientation checks:

| # | Mission Stage | Legacy Zone C (`X=335..375 mm`) | Proposed 4-DOF Zone C (`X=215..255 mm`) | Exact Diagnostic Finding |
|---|---|---|---|---|
| 1 | `HOME` | PASS | PASS | Elevated safe pose (`sigma_min=0.0948`) |
| 2 | `APPROACH_NEEDLE_HOLDER` | PASS | PASS | Pitch `+21.1°` (legacy) vs `+34.6°` (proposed) |
| 3 | `GRASP_NEEDLE` | PASS | PASS | `link_6` Z `150.0 mm` (legacy) vs `179.8 mm` (proposed) |
| 4 | `APPROACH_ENTRY` | PASS | PASS | Hover +25 mm above silicone entry |
| 5 | `ALIGN_NEEDLE` | **FAIL** | **PASS** | Legacy pitch `+31.6°` is `18.4°` too shallow; Proposed achieves **`+48.94°`** |
| 6 | `EXECUTE_FIRST_PENETRATION` | **FAIL** | **FAIL** | Tip tracks to `0.04 mm`, **BUT** at mid-bite `tool0` drops to `66.9 mm` (`< 75 mm` clearance, jaws hit `80 mm` silicone surface because J5 pitch cannot tilt upward during J6 bite!) |
| 7 | `DETECT_NEEDLE_EMERGENCE` | **FAIL** | **FAIL** | Blocked by Stage 6 jaw-clearance shortfall |
| 8 | `RELEASE_NEEDLE` | **FAIL** | **FAIL** | Blocked by Stage 6 (gripper itself opens independently) |
| 9 | `REPOSITION_GRIPPER` | PASS | PASS | Linear retract `0.00 mm` error |
| 10 | `REGRASP_NEEDLE` | PASS | PASS | Exact analytical J6 roll aligns jaws perpendicular to tangent (`dot=0.000`) |
| 11 | `COMPLETE_PAIR` | **FAIL** | **FAIL** | Curved extraction (`+45°..+72°`) exceeds `5.0 mm` position tolerance (`6.01 mm`) due to missing J4/J5 orientation freedom along circular needle arc |
| 12 | `APPROACH_NEXT_PAIR` | PASS | PASS | Reaches Pair 1 hover cleanly (`+43.9°` proposed) |
| 13 | `RETURN_HOME` | PASS | PASS | Clean return to 4-DOF HOME |
| **Total** | | **8 / 13 PASS** | **9 / 13 PASS** | **Honest 4-DOF kinematic boundary identified** |

### Recommended Mechanical & Workstation Adaptations for Full 4-DOF Autonomous Suturing

1. **Relocate Workstation Zones Inward**: Move Zone C silicone pad from `X = 350 mm` to **`X = 225–245 mm`**, Zone B holder to `(215, +115 mm)`, and Zone D station to `(200, -155 mm)` — this immediately restores `+47°..+52°` downward approach pitch and lifts manipulability $\sigma_{\min}$ by `+52%` (`0.067 → 0.103`).
2. **Angled Needle-Driver Jaw Tip (`30°–45°` swan-neck offset)**: Adding a fixed `25–30 mm` distal standoff / `35°` downward-angled jaw tip raises `tool0` by `+18–22 mm` at mid-bite, eliminating the `66.9 mm` jaw-to-silicone collision without needing an extra servo!
3. **Tilted Silicone Fixture (`20°–30°` wedge) + Simplified Linear-Arc Extraction**: Tilting the silicone training pad toward the base aligns the natural 4-DOF coupled pitch (`~49°`) with the optimal needle entry normal, and revising extraction from a fixed 6-DOF spatial arc to a 4-DOF J6-roll + radial-lift curve eliminates the Stage 11 orientation conflict.
