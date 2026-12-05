# SURGISUTURE AI — ROS 2 Jazzy Workspace

Enterprise-grade ROS 2 Jazzy robotic architecture for **SURGISUTURE AI**, an AI-assisted 6-DOF + gripper robotic suturing research prototype targeting an NVIDIA Jetson Orin Nano (simulation-first, silicone skin model only under human supervision).

> **Current Implementation Status**: **Milestone 1 — ROS 2 Foundation**
> Only Milestone 0 (Environment Audit) and Milestone 1 (Workspace, Custom Interfaces, Core C++ Safety/Protocol Foundations, Diagnostics Node, Launch Files, Unit Tests) are implemented so far. Simulation (Gazebo Harmonic/MoveIt 2), CAD URDF, ESP32 hardware drivers, A075V vision, and ACT learning are scheduled in Milestones 2–8.

## Workspace Layout

- `src/surgisuture_interfaces` (`ament_cmake`) — Custom `.msg`, `.srv`, `.action` (C++ & Python bindings)
- `src/surgisuture_hardware` (`ament_cmake` / C++) — `ITransport`, `MockTransport`, CRC16-CCITT (ESP32 drivers in Milestone 4)
- `src/surgisuture_control` (`ament_cmake` / C++) — `JointSafetyGuard` (ros2_control `SystemInterface` in Milestone 3/4)
- `src/surgisuture_description` (`ament_cmake`) — Scaffold awaiting Fusion 360 CAD export (Milestone 2)
- `src/surgisuture_moveit` (`ament_cmake`) — Scaffold for MoveIt 2 config (Milestone 3)
- `src/surgisuture_simulation` (`ament_cmake`) — Scaffold for Gazebo Harmonic worlds (Milestone 3)
- `src/surgisuture_teleop` (`ament_python`) — Scaffold for Master-Slave mapping & S-curve (Milestone 5)
- `src/surgisuture_vision` (`ament_python`) — Scaffold for Sipeed A075V RGB-D perception (Milestone 6)
- `src/surgisuture_learning` (`ament_python`) — Scaffold for demonstration recording & ACT (Milestone 7)
- `src/surgisuture_mission` (`ament_python`) — Scaffold for supervised suturing mission server (Milestone 8)
- `src/surgisuture_bringup` (`ament_python`) — `system_diagnostics_node`, YAML/DDS configs, foundation launch files

## Quickstart (Milestone 1)

```bash
cd ~/surgisuture_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --parallel-workers 2
source install/setup.bash
colcon test --parallel-workers 2
colcon test-result --verbose
ros2 launch surgisuture_bringup foundation.launch.py
```

## Documentation Index

- [Architecture](docs/ARCHITECTURE.md)
- [ROS 2 Topics & Interfaces](docs/ROS2_TOPICS.md)
- [Safety Design](docs/SAFETY_DESIGN.md)
- [Installation Guide](docs/INSTALLATION_GUIDE.md)
- [Testing Guide](docs/TESTING_GUIDE.md)
- [Development Roadmap](docs/DEVELOPMENT_ROADMAP.md)
