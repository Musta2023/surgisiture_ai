# surgisuture_description

Single-source-of-truth URDF/Xacro robot description and exported CAD meshes for the **SURGISUTURE AI** 6-DOF + parallel-gripper surgical arm (`SURGISUTURE_Assemblage_V2.step`).

## Kinematic Chain & Actuators (7x MG996R)

Canonical zero pose (`q = 0`): non-singular L-shaped home (base column `+Z`, upper arm `+Z`, forearm and wrist `+X`, parallel jaws closed at `0.0 m`).

| Joint | Type | Parent → Child | Origin `(x, y, z)` m | Axis | Reducer (CAD) | Limits | CAD Pose |
|---|---|---|---|---|---|---|---|
| `joint_1` | revolute | `base_link` → `link_1` | `(0.000, 0.000, 0.135)` | `0 0 1` | Direct `1:1` | `[-1.571, +1.571]` rad | `0.000` rad |
| `joint_2` | revolute | `link_1` → `link_2` | `(0.000, 0.000, 0.000)` | `0 1 0` | Planetary `4:1` (20T/60T) | `[-1.571, +1.571]` rad | `-0.401` rad (`-22.95°`) |
| `joint_3` | revolute | `link_2` → `link_3` | `(0.000, -0.060, 0.150)` | `0 1 0` | Planetary `7:1` (12T/72T) | `[-1.571, +2.094]` rad | `+0.851` rad (`+48.75°`) |
| `joint_4` | revolute | `link_3` → `link_4` | `(0.122575, 0.000, 0.000)` | `1 0 0` | Direct `1:1` | `[-1.571, +1.571]` rad | `0.000` rad |
| `joint_5` | revolute | `link_4` → `link_5` | `(0.053424, 0.030, 0.000)` | `0 1 0` | Planetary `4:1` (20T/60T) | `[-1.571, +1.571]` rad | `-0.133` rad (`-7.62°`) |
| `joint_6` | revolute | `link_5` → `link_6` | `(0.122576, 0.000, 0.000)` | `1 0 0` | Direct `1:1` | `[-1.571, +1.571]` rad | `0.000` rad |
| `gripper_left_finger_joint` | prismatic | `link_6` → `gripper_left_finger_link` | `(0, 0, 0)` | `0 1 0` | Crank-slider (`r=7.5 mm, L=12 mm`) | `[0.000, 0.006]` m | `0.00253` m |
| `gripper_right_finger_joint` | prismatic (mimic) | `link_6` → `gripper_right_finger_link` | `(0, 0, 0)` | `0 -1 0` | Mimic `×1.0` of left jaw | `[0.000, 0.006]` m | `0.00253` m |
| `tool0_joint` | fixed | `link_6` → `tool0` | `(0.122220, 0.000, 0.000)` | — | TCP at jaw tips | — | — |

## Files

- `urdf/surgisuture_arm.urdf.xacro` — Modular Xacro entrypoint (supports `use_gazebo`, `use_ros2_control`, `controllers_file`)
- `urdf/surgisuture_arm.urdf` — Pre-compiled standalone URDF (works immediately without `xacro`)
- `meshes/visual/*.stl` — Lightweight multi-material visual STLs (slate body, dark base, blue seam rings)
- `meshes/collision/*.stl` — Fast convex-hull collision STLs for Gazebo Harmonic & MoveIt 2
- `config/joint_limits.yaml` — Joint limits, planetary gear ratios, and CAD reference angles

## Quick Preview (RViz2)

```bash
source /opt/ros/jazzy/setup.bash
source ~/surgisuture_ws/install/setup.bash
ros2 launch surgisuture_description display.launch.py
```
