# SURGISUTURE AI — Silicone Skin & Surgical Needle Model Report

**Date:** 2026-12-05  
**Tests Covered:** Test 7 (Silicone Spawning), Test 8 (Incision Visualization), Test 9 (Needle Spawning & Collision)

---

## 1. Silicone Skin Training Phantom (`models/silicone_skin/`)

- **World Placement:** `(0.350, -0.030, 0.000) m`, mounted on an anodized surgical fixture (`0.180 × 0.130 × 0.070 m`) placing the upper silicone working surface at **`z = 0.080 m`**.
- **Silicone Pad Dimensions:** `165.56 × 116.75 × 10.0 mm` (verified from `meshes/silicone_pad_incised.stl`).
- **Linear Incision Groove:** Centered on the upper face along `X` (`x ∈ [0.310, 0.390] m`, `y = -0.030 m`):
  - Length: `80.0 mm` (`79.6 mm` inner wound liner `meshes/incision_groove.stl`)
  - Width: `3.0 mm`
  - Depth: `3.5 mm` (leaving `6.5 mm` solid silicone base thickness)
  - Rendered with distinct dark-red wound lining inside the recessed groove while keeping the main collision geometry a clean `165.56 × 116.75 × 10.0 mm` primitive box for stable DART contact detection.
- **Compliant Contact & Sensor Configuration:**
  - Surface parameters: `mu = 1.15`, `kp = 25000 N/m`, `kd = 80 N·s/m`, `min_depth = 0.0005 m`.
  - Equipped with Gazebo Harmonic `<sensor name="silicone_contact_sensor" type="contact">` publishing on `/suturing/gz/silicone/contact`.
- **Documented Physical Limitation (v1 vs v2):**
  - v1 models the silicone pad as a **rigid body with compliant contact parameters** and a static geometric visual groove.
  - Real tissue deformation and needle penetration through solid silicone are **NOT** faked by disabling collisions. Soft-body / FEM parameters (`E = 60 kPa`, `nu = 0.48`, tear threshold `1.8 N`) are prepared in `models/silicone_skin/materials/silicone_skin.yaml` for v2.

---

## 2. Curved Surgical Needle (`models/surgical_needle/`)

- **Geometry:** Curved 3/8-circle surgical needle (`R = 16.0 mm`, `150°` arc, `1.4 mm` body diameter tapering to a sharp conical point at one end and a swage collar at the other).
  - Visual mesh: `meshes/surgical_needle_visual.stl` (`1280` faces, **watertight = True**, extents `1.61 × 31.84 × 13.17 mm`).
  - Collision geometry: **6 tilted capsule segments** (`radius = 0.805 mm`, `length = 6.926 mm`) tracing the exact `150°` circular arc — avoids unstable single-sphere or high-poly mesh collisions.
- **Mass & Inertia (Documented Approximation):**
  - Real AISI 316L stainless-steel mass (`8000 kg/m³`) for this volume is `0.441 g` (`0.000441 kg`).
  - Stabilized simulation mass is set to **`0.005 kg` (`5.0 g`)** with positive-definite inertia tensor (`Ixx = 9.8e-7`, `Iyy = 5.6e-7`, `Izz = 9.2e-7 kg·m²`) to prevent DART rigid-body mass-ratio instability alongside `300 g` robot links.
- **Attachment & Release Mechanism:**
  - Dynamic (`<static>false</static>`) rigid body attached/released cleanly to `link_6` via Gazebo Harmonic's `gz::sim::systems::DetachableJoint` plugin and ROS 2 `needle_attachment_manager` services (`/suturing/needle/attach`, `/suturing/needle/release`).
  - Equipped with `<sensor name="needle_contact_sensor" type="contact">` on `/suturing/gz/needle/contact`.
