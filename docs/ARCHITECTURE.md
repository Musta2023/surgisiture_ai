# SURGISUTURE AI — Software Architecture

**Status**: Milestone 1 implemented; Milestones 2–8 scaffolded with explicit package boundaries.

## Hybrid C++ / Python Design Rationale

| Package | Build Type | Role | Current Status |
|---|---|---|---|
| `surgisuture_interfaces` | `ament_cmake` | ROS 2 contracts (`.msg`, `.srv`, `.action`) for C++ & Python | **Implemented (M1)** |
| `surgisuture_hardware` | `ament_cmake` (C++) | `ITransport`, `MockTransport`, CRC16-CCITT, future ESP32 drivers | **Foundation (M1)** / Drivers (M4) |
| `surgisuture_control` | `ament_cmake` (C++) | `JointSafetyGuard`, future `ros2_control` `SystemInterface` | **Foundation (M1)** / Control (M3–M4) |
| `surgisuture_description` | `ament_cmake` | Single-source-of-truth URDF/Xacro & Fusion 360 meshes | Scaffold (M2) |
| `surgisuture_moveit` | `ament_cmake` | MoveIt 2 SRDF, kinematics, OMPL/collision config | Scaffold (M3) |
| `surgisuture_simulation` | `ament_cmake` | Gazebo Harmonic worlds, silicone model, bridge configs | Scaffold (M3) |
| `surgisuture_teleop` | `ament_python` | Master-Slave mapping, calibration, filtering, S-curve | Scaffold (M5) |
| `surgisuture_vision` | `ament_python` | Sipeed A075V RGB-D perception & eye-to-hand TF | Scaffold (M6) |
| `surgisuture_learning` | `ament_python` | Episode recorder (LeRobot-compatible) & ACT inference | Scaffold (M7) |
| `surgisuture_mission` | `ament_python` | Supervised suturing mission server | Scaffold (M8) |
| `surgisuture_bringup` | `ament_python` | Host diagnostics node, YAML/DDS configs, launch files | **Implemented (M1)** |

## Package Dependency Graph

```mermaid
flowchart TD
    IFACE["surgisuture_interfaces"]
    HW["surgisuture_hardware (C++)"]
    CTL["surgisuture_control (C++)"]
    DESC["surgisuture_description"]
    SIM["surgisuture_simulation"]
    MOV["surgisuture_moveit"]
    TEL["surgisuture_teleop (Py)"]
    VIS["surgisuture_vision (Py)"]
    LRN["surgisuture_learning (Py)"]
    MIS["surgisuture_mission (Py)"]
    BRING["surgisuture_bringup (Py)"]

    HW --> IFACE
    CTL --> IFACE
    SIM --> DESC
    SIM --> CTL
    MOV --> DESC
    MOV --> CTL
    TEL --> IFACE
    VIS --> IFACE
    LRN --> IFACE
    MIS --> IFACE
    BRING --> IFACE
    BRING --> HW
    BRING --> CTL
    BRING --> DESC
    BRING --> SIM
    BRING --> MOV
    BRING --> TEL
    BRING --> VIS
    BRING --> LRN
    BRING --> MIS
```
