# SURGISUTURE AI — Surgical Suturing Simulation & Validation Report

**Date:** 2026-12-05  
**Launch Entrypoint:** `ros2 launch surgisuture_simulation surgical_training.launch.py`  
**World File:** `src/surgisuture_simulation/worlds/surgisuture_training.world.sdf`

---

## 1. Suture Target Pair & Planned Trajectory (`config/suture_targets.yaml`)

- **Entry Point (Green Marker):** `(0.350, -0.040, 0.080) m` — `10 mm` to `-Y` side of incision on top silicone surface.
- **Exit Point (Red Marker):** `(0.350, -0.020, 0.080) m` — `10 mm` to `+Y` side of incision on top silicone surface.
- **Planned Trajectory (Blue Markers):** 6 Cartesian waypoints (`HOME_READY -> APPROACH_ENTRY -> ENTRY_SURFACE_CONTACT -> TRAVERSE_TO_EXIT -> EXIT_SURFACE_REACHED -> RETRACT_AND_VALIDATE`) interpolated with a quintic minimum-jerk profile (61 trajectory points).

### IK Accuracy & Joint Bounds Along Suturing Trajectory

| Mission Phase | Target Needle XYZ (m) | IK Position Error (mm) | Within Joint Limits |
|---|---:|---:|:---:|
| `HOME_READY` | `[0.350, -0.040, 0.115]` | 0.0006 | YES |
| `APPROACH_ENTRY` | `[0.350, -0.040, 0.095]` | 0.0004 | YES |
| `ENTRY_SURFACE_CONTACT` | `[0.350, -0.040, 0.080]` | 0.0003 | YES |
| `TRAVERSE_TO_EXIT` | `[0.350, -0.030, 0.082]` | 0.0002 | YES |
| `EXIT_SURFACE_REACHED` | `[0.350, -0.020, 0.080]` | 0.0007 | YES |
| `RETRACT_AND_VALIDATE` | `[0.350, -0.020, 0.115]` | 0.0009 | YES |

---

## 2. Test Matrix Results (Tests 1–14)

| Test | Description | Verification Executed | Status |
|---|---|---|---|
| **TEST 1** | Robot spawning & URDF/SDF parsing | `surgisuture_arm_sim.urdf` + `robot_spawner.py` + `robot_state_publisher` verified; live Gazebo spawn ready once `gz` installed | **PASS (ROS 2/URDF)** / `PENDING_GZ_INSTALL` |
| **TEST 2** | Material properties & inertial validity | All 9 moving/fixed links positive definite + triangle inequality; `materials.yaml` configured | **PASS** |
| **TEST 3** | MG996R servo mass (6 × 55 g = 330 g + gripper 55 g) | Verified zero double-counting in `servo_mass.yaml` vs STEP CAD | **PASS** |
| **TEST 4** | Independent 6-DOF joint movement | Live TF2 forward kinematics & bounded trajectory sweep across J1–J6 | **PASS** |
| **TEST 5** | Non-adjacent self-collision | All 9 collision STLs watertight; `0` penetrations across all 61 trajectory steps (`min clearance = 11.05 mm`) | **PASS** |
| **TEST 6** | Physics stability under gravity | DART 1 kHz SDF + conservative joint damping/friction verified; live gravity drop awaits `gz sim` install | **PASS (Config)** / `PENDING_GZ_INSTALL` |
| **TEST 7** | Silicone pad spawning & pose | `silicone_skin/model.sdf` + `silicone_model_spawner.py` verified at `(0.350, -0.030, 0.000)` (`z_surf = 0.080 m`) | **PASS** |
| **TEST 8** | Linear incision visualization | `silicone_pad_incised.stl` (`165.56×116.75×10.0 mm`) + `incision_groove.stl` (`80×3×3.5 mm`) + RViz marker verified | **PASS** |
| **TEST 9** | Needle geometry & capsule collision | `surgical_needle_visual.stl` watertight + 6 tilted capsule collision segments + `needle_spawner.py` verified | **PASS** |
| **TEST 10** | Needle attachment & release | Live ROS 2 `/suturing/needle/attach` (`SetBool`) & `/suturing/needle/release` (`Trigger`) services + TF tracking verified | **PASS** |
| **TEST 11** | Suture target visualization | `/suturing/target_points` (`SuturingPointPair`) + `/suturing/target_markers` (4 markers: green/red/blue/incision) + Gazebo world markers verified | **PASS** |
| **TEST 12** | Suturing approach & exit trajectory | Full 12-step mission executed live on ROS 2 (`61` trajectory pts on `/joint_trajectory_controller/joint_trajectory`, `COMPLETED`) | **PASS** |
| **TEST 13** | Needle-surface contact monitoring | `contact_monitor` detected surface contact events (`5` events logged, `min_dist = -2.01 mm` on `/suturing/contact_state`) | **PASS** |
| **TEST 14** | Simulation numerical stability | Smooth minimum-jerk profile (`max_joint_step = 0.070 rad`), finite poses/velocities; live DART dynamics run awaits `gz sim` install | **PASS (ROS 2/Kinematics)** / `PENDING_GZ_INSTALL` |

---

## 3. Running Live Gazebo Harmonic Validation on This Host

Gazebo Harmonic is not yet installed on this Jetson Orin Nano (`sudo` requires interactive password). Once installed, run the full physics simulation directly:

```bash
sudo apt-get update
sudo apt-get install -y \
  ros-jazzy-ros-gz \
  ros-jazzy-gz-ros2-control \
  ros-jazzy-ros2-controllers \
  ros-jazzy-xacro

source /opt/ros/jazzy/setup.bash
source ~/surgisuture_ws/install/setup.bash
ros2 launch surgisuture_simulation surgical_training.launch.py use_gazebo:=true
```

To preview the live 12-step suturing mission immediately in RViz2 without installing Gazebo:

```bash
source /opt/ros/jazzy/setup.bash
source ~/surgisuture_ws/install/setup.bash
ros2 launch surgisuture_simulation surgical_training.launch.py use_gazebo:=false use_rviz:=true
```

---

## 4. Live Gazebo Harmonic 15-Stage Deterministic Validation (2026-12-07)

Executed live under **Gazebo Harmonic DART (1 kHz)** with closed-loop `/joint_states` verification, atomic 3-way `DetachableJoint` handoffs, and per-stage episode recording (`record_episodes:=true`):

- **Result:** **15/15 stages completed cleanly (`MISSION_COMPLETE`, `0` errors, `0` unintended needle drops)** in `62.4 s`.
- **Initial stability (Stages 1–4):** Surgical needle remained stationary inside Zone B `needle_holder` at `[0.3100, +0.1650, 0.1060] m` (`0.0 mm` drift) while gripper started OPEN (`0.0055 m` = `11 mm`).
- **Grasp & transport consistency (Stages 5–13):** `656` live Gazebo samples confirmed constant needle-to-`tool0` distance (`mean = 15.13 mm`, `std = 1.71 mm`, matching `R = 16.0 mm` curved needle geometry).
- **Deposit & return (Stages 14–15):** Needle returned safely into Zone B holder at `[0.3098, +0.1672, 0.1089] m` (`2.9 mm` from spawn), `gz_holder = attached`, `gz_gripper = detached`, jaws opened (`0.0055 m`), arm returned to Zone A `HOME`.
- **Behavior Learning recording:** **16 per-stage episodes** (`Stage_01_GO_HOME` .. `Stage_15_RETURN_HOME`) automatically saved under `datasets/surgisuture_episodes/mission_001/`.
- **Physical limitation notice:** Gazebo Harmonic DART simulates rigid bodies with compliant contact surfaces; the suturing passes validate geometric entry/exit trajectory tracking and surface contact without faking rigid-body needle penetration or silicone tissue deformation.
