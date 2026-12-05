# SURGISUTURE AI — Installation Guide (Jetson Orin Nano)

## Audited Baseline Host
- **Board**: NVIDIA Jetson Orin Nano Engineering Reference Developer Kit Super (`MAXN_SUPER`)
- **OS**: Ubuntu 24.04.5 LTS (`aarch64`)
- **JetPack / L4T**: JetPack `7.2.2` / L4T `R39.2.2` / Kernel `6.8.12-1021-tegra` *(do NOT upgrade)*
- **ROS 2**: ROS 2 Jazzy (`/opt/ros/jazzy`, `ros-jazzy-desktop`, `ros-dev-tools`)

## Recommended Host Preparation (Run with `sudo`)

```bash
# 1. Optional Milestone 1 diagnostics & CycloneDDS packages
sudo apt-get update
sudo apt-get install -y \
  ros-jazzy-diagnostic-updater \
  ros-jazzy-diagnostic-aggregator \
  ros-jazzy-rmw-cyclonedds-cpp \
  ninja-build

# 2. Serial port permissions for ESP32 Master/Slave (effective after re-login)
sudo usermod -aG dialout "$USER"

# 3. 8 GiB NVMe swapfile (prevents OOM during C++ builds & Gazebo/MoveIt on 7.3 GiB RAM)
sudo fallocate -l 8G /swapfile
sudo chmod 600 /swapfile
sudo mkswap /swapfile
sudo swapon /swapfile
echo '/swapfile none swap sw 0 0' | sudo tee -a /etc/fstab
sudo sysctl -w vm.swappiness=10
```

## Build Workspace

```bash
cd ~/surgisuture_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --parallel-workers 2
source install/setup.bash
```
