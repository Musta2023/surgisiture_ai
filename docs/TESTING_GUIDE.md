# SURGISUTURE AI — Testing Guide

## Build & Unit Test Suite (Milestone 1)

```bash
cd ~/surgisuture_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --parallel-workers 2
source install/setup.bash
colcon test --parallel-workers 2
colcon test-result --verbose
```

### Covered Tests (Milestone 1)
- `surgisuture_hardware` (GTest): `test_transport_crc` — CRC16-CCITT check vector & bit-flip detection, `MockTransport` closed-state rejection and open I/O.
- `surgisuture_control` (GTest): `test_joint_safety_guard` — disarmed-by-default invariant, operator-confirmed arming, position & velocity clamping, NaN rejection, latched E-stop.
- `surgisuture_bringup` (pytest): `test_system_diagnostics` — `/proc/meminfo` parsing, `OK`/`WARN`/`ERROR` health thresholds, live host metrics collection.
- `surgisuture_teleop`, `surgisuture_vision`, `surgisuture_learning`, `surgisuture_mission` (pytest): package import and `surgisuture_interfaces` contract smoke tests.

## Runtime Smoke Test (Milestone 1)

```bash
source /opt/ros/jazzy/setup.bash
source ~/surgisuture_ws/install/setup.bash
ros2 interface list | grep surgisuture_interfaces
ros2 launch surgisuture_bringup foundation.launch.py
# In a second terminal:
ros2 topic echo /diagnostics --once
ros2 topic echo /surgisuture/safety/heartbeat --once
```
