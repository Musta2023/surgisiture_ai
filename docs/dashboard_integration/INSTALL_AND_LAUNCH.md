# SURGISUTURE AI — Installation, Tailscale Pairing & Launch Guide (Phase 2)

## 1. Prerequisites & Build

Python dependencies (installed on Jetson Nano):
```bash
python3 -m pip install --user --break-system-packages fastapi uvicorn websockets httpx pydantic
```

Build and test both packages:
```bash
source /opt/ros/jazzy/setup.bash
source ~/surgisuture_ws/install/setup.bash
cd ~/surgisuture_ws

colcon build --symlink-install --packages-select surgisuture_dashboard_bridge surgisuture_vision_remote --parallel-workers 2
source install/setup.bash

pytest -v src/surgisuture_dashboard_bridge/test src/surgisuture_vision_remote/test src/surgisuture_teleop/test
```

---

## 2. Resolving Tailscale Connectivity to Imad's PC (`100.74.181.15`)

Current live Tailscale audit on Jetson (`team`, `100.107.26.55`):
- `spark-20d1` (`100.75.244.79`): **ONLINE (Direct WireGuard, `12 ms` RTT)**
- `100.74.181.15` (Imad's PC): **`no matching peer`** (not yet enrolled or shared on the Jetson's Tailnet `yantheone0@`).

**Action required to connect Imad's PC**:
1. Share Imad's PC node (`100.74.181.15`) with `yantheone0@` via Tailscale Admin Console -> Machines -> Share, **OR** enroll Imad's PC into the same Tailnet.
2. Verify live reachability from Jetson (zero robot motion):
   ```bash
   python3 ~/surgisuture_ws/src/surgisuture_dashboard_bridge/scripts/check_dashboard_network.py \
     --base-url http://100.74.181.15:8000 \
     --spark-host 100.75.244.79 \
     --spark-base-url http://100.75.244.79:8100
   ```
3. Validate explicitly labeled synthetic `/ws/robot` joints before connecting hardware:
   ```bash
   python3 ~/surgisuture_ws/src/surgisuture_dashboard_bridge/scripts/test_synthetic_twin_stream.py \
     --protocol robot --unit rad \
     --ws-url ws://100.74.181.15:8000/ws/robot \
     --rate-hz 20 --duration-s 10
   ```

---

## 3. Launching the Dashboard Bridge (`/ws/robot` or Legacy `/ws/twin`)

### Latest Bidirectional `/ws/robot` Mode (Default)
```bash
source /opt/ros/jazzy/setup.bash
source ~/surgisuture_ws/install/setup.bash
export DASHBOARD_BASE_URL=http://100.74.181.15:8000
export DASHBOARD_ROBOT_WS_URL=ws://100.74.181.15:8000/ws/robot
export DASHBOARD_WS_TRANSPORT=robot
export JETSON_API_TOKEN=<strong-random-token>
export REQUIRE_TAILSCALE_SOURCE=true

ros2 launch surgisuture_dashboard_bridge dashboard_bridge.launch.py
```

### Combined Physical 3-DOF Stack + Dashboard Bridge (Starts DISARMED)
```bash
ros2 launch surgisuture_dashboard_bridge physical_3dof_with_dashboard.launch.py \
  dashboard_base_url:=http://100.74.181.15:8000 \
  dashboard_robot_ws_url:=ws://100.74.181.15:8000/ws/robot \
  ws_transport:=robot \
  telemetry_rate_hz:=20.0 \
  stop_strategy:=hold_pose
```

### Legacy `/ws/twin` Fallback Mode
```bash
ros2 launch surgisuture_dashboard_bridge dashboard_bridge.launch.py \
  ws_transport:=twin \
  dashboard_ws_url:=ws://100.74.181.15:8000/ws/twin
```

---

## 4. Launching Remote Vision AI on Jetson (`surgisuture_vision_remote`)

1. Audit or deploy the Vision AI inference service on **NVIDIA Spark (`100.75.244.79`)** following [`spark_adapter/README.md`](file:///home/team/surgisuture_ws/src/surgisuture_vision_remote/spark_adapter/README.md).
2. Calibrate the overhead Logitech C920 RGB camera and fill out a validated YAML based on [`camera_calibration_template.yaml`](file:///home/team/surgisuture_ws/src/surgisuture_vision_remote/config/camera_calibration_template.yaml).
3. Launch the ROS 2 remote Vision client on Jetson (publishes directly into `/vision/ai_observation`, `/vision/mask_image`, `/vision/edges_image`, and `/vision/target_points`):
   ```bash
   source /opt/ros/jazzy/setup.bash
   source ~/surgisuture_ws/install/setup.bash
   export SPARK_BASE_URL=http://100.75.244.79:<CONFIRMED_SPARK_PORT>
   export SPARK_API_TOKEN=<spark-token>

   ros2 launch surgisuture_vision_remote remote_vision.launch.py \
     spark_base_url:=http://100.75.244.79:<CONFIRMED_SPARK_PORT> \
     inference_rate_hz:=5.0 \
     camera_calibration_file:=/path/to/validated_c920_calibration.yaml \
     calibration_validated:=true
   ```
   *(Keep `calibration_validated:=false` during initial pixel/mask testing so metric 3D targets are safely rejected until real calibration is confirmed.)*
