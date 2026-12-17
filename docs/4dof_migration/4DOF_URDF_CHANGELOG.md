# SURGISUTURE AI — 4-DOF URDF & Xacro Changelog (Phase 1)

**Date:** 2026-12-16  
**Branch:** `feature/surgisuture-4dof-migration`  
**Package:** `surgisuture_description`  

---

## 1. Kinematic Tree Change

**Historical 6-DOF Chain (preserved untouched in `urdf/legacy_6dof/` & `urdf/surgisuture_arm.urdf`):**
`world -> base_link -> [joint_1] -> link_1 -> [joint_2] -> link_2 -> [joint_3] -> link_3 -> [joint_4] -> link_4 -> [joint_5] -> link_5 -> [joint_6] -> link_6 -> {gripper_left/right_finger_link, tool0}`

**New 4-DOF Chain (`urdf/surgisuture_arm.urdf.xacro` & generated `surgisuture_arm_4dof*.urdf`):**
```text
world
 └── base_fixed_joint (fixed)
      └── base_link (0.4008 kg, embeds J1 MG996R 55 g)
           └── joint_1 [revolute Z, 1:1]
                └── link_1 (0.3052 kg, embeds J2 MG996R 55 g)
                     └── joint_2 [revolute Y, 4:1]
                          └── link_2 (0.3663 kg, embeds J3 MG996R 55 g)
                               └── joint_3 [revolute Y, 7:1]
                                    └── link_3 (0.3011 kg, embeds J6 MG996R 55 g)
                                         ├── [optional j6_adapter_fixed_joint -> j6_adapter_link if j6_adapter_length_m > 0]
                                         └── joint_6 [revolute X, xyz=(0.122575, 0, 0)]
                                              └── link_6 (0.2064 kg, embeds Gripper MG996R 55 g)
                                                   ├── gripper_left_finger_joint [prismatic +Y, 0..6 mm] -> gripper_left_finger_link (0.0050 kg)
                                                   ├── gripper_right_finger_joint [prismatic -Y, mimic 1.0x] -> gripper_right_finger_link (0.0050 kg)
                                                   └── tool0_joint [fixed, xyz=(0.122220, 0, 0)] -> tool0 (TCP)
```

---

## 2. Removed Components & Mass/Inertia Reconciliation

| Removed Component | Mass Removed (kg) | Embedded Servo Removed |
|---|---:|---|
| `link_4` (`G4` structural housing + J5 4:1 planetary reducer + `J5_90_MG996R`) | `-0.305474` | `J5_90_MG996R` (`-0.055 kg`) |
| `link_5` (`G5` structural forearm tube + `J6_90_MG996R`) | `-0.307424` | `J6_90_MG996R` (`-0.055 kg`) |
| `joint_4` (`link_3 -> link_4`), `joint_5` (`link_4 -> link_5`) | `0.0` | *(removed from URDF, `ros2_control`, Gazebo, slider GUI)* |
| **Total Removed** | **`-0.612898 kg`** | **`2 × 0.055 = -0.110 kg`** |

- **New total 4-DOF mass (provisional coaxial mount):** **`1.589796 kg`** (`2.202694 - 0.612898`).
- **Anti-double-counting proof:** `link_3` (`0.301081 kg`) already embeds the distal `X`-axis `55 g` MG996R servo at `[0.07508, 0.01019, 0] m` (identical within `0.001 mm` to `link_5`'s flange). Remaining servos = **`4 × 0.055 = 0.220 kg`** arm servos + **`0.055 kg`** gripper servo = **`0.275 kg`**, each counted exactly once.
- **Inertia validation:** All 7 dynamic links verified strictly positive definite with triangle inequality satisfied.

---

## 3. Provisional Geometry Notice (`cad_geometry_validated: false`)

- The coaxial `link_3 -> joint_6` transform (`xyz="0.122575 0.0 0.0"`, `rpy="0 0 0"`, `axis="1 0 0"`) is explicitly flagged **provisional** pending an updated 4-DOF CAD/STEP assembly.
- Parameterized `j6_adapter_length_m` (default `0.0 m`) and `j6_adapter_mass_kg` (default `0.0 kg`) allow adding a physical spacer/adapter cleanly without refactoring the Xacro tree.

---

## 4. Modified & Preserved Files

- **Preserved untouched (6-DOF historical references):** `urdf/surgisuture_arm.urdf`, `urdf/surgisuture_arm_sim.urdf`, `urdf/legacy_6dof/*.xacro`, `SURGISUTURE_Assemblage_V2.step`.
- **Modified:** `urdf/surgisuture_arm_macro.xacro`, `urdf/surgisuture_ros2_control.xacro`, `urdf/surgisuture_gazebo.xacro`, `urdf/surgisuture_arm.urdf.xacro`, `config/joint_limits.yaml`, `scripts/joint_state_gui.py`, `launch/display.launch.py`.
- **Generated:** `urdf/surgisuture_arm_4dof.urdf`, `urdf/surgisuture_arm_4dof_sim.urdf`.
