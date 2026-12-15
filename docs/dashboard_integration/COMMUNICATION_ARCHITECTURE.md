# SURGISUTURE AI — Distributed 3-Machine Communication Architecture (Phase 2)

**Packages**: [`surgisuture_dashboard_bridge`](file:///home/team/surgisuture_ws/src/surgisuture_dashboard_bridge) & [`surgisuture_vision_remote`](file:///home/team/surgisuture_ws/src/surgisuture_vision_remote)  
**Responsible for ROS 2 & Robotic Integration**: Mustapha Laaraj

---

## 1. Three-Machine Tailscale Overlay Topology

```mermaid
flowchart LR
    subgraph HW["Physical Hardware (Local USB / I2C / PWM)"]
        MASTER["ESP32 Master<br/>Potentiometers J1-J3"]
        SLAVE["ESP32 Slave + PCA9685<br/>500 Hz Quiet-Valley ADC<br/>Jerk-Limited S-Curve"]
        CAM["Logitech C920<br/>Overhead RGB Camera"]
        HWESTOP["Independent Hardware<br/>Servo-Power E-Stop"]
        HWESTOP -.-> SLAVE
    end

    subgraph JETSON["NVIDIA Jetson Nano (100.107.26.55 / team.taild68166.ts.net)"]
        subgraph RT["Critical 50 Hz Control Stack (Unmodified)"]
            MB["physical_master_serial_bridge"]
            SB["physical_slave_serial_bridge"]
            SM["hardware_safety_manager<br/>(13-State FSM)"]
            TM["physical_teleop_mapper<br/>(1:1 / 4:1 / 7:1)"]
        end

        subgraph VIS["surgisuture_vision_remote (Async Isolated)"]
            PRE["ImagePreprocessor<br/>5 Hz Latest-Frame JPEG"]
            SCLI["SparkInferenceClient<br/>Bounded Concurrency = 1"]
            VAL["ObservationValidator +<br/>RGBPlaneCoordinateTransformer<br/>(Pinhole Ray-Plane + TF2)"]
        end

        subgraph BRIDGE["surgisuture_dashboard_bridge (Async Isolated)"]
            CONV["JointCoordinateConverter<br/>(Single Reduction 1:1/4:1/7:1)"]
            CAMENC["CameraFrameBuffer<br/>(Same-Stamp RGB+Mask+Edges)"]
            INC["IncidentDetector<br/>(Edge-Triggered Cooldown)"]
            WSR["WebSocketRobotClient (/ws/robot)<br/>Priority 0: stop/stitch/incident/ping<br/>Priority 1: 20 Hz joints<br/>Priority 2: ai & 2-3 Hz camera"]
            WST["Legacy WebSocketTwinClient<br/>(/ws/twin, mutually exclusive)"]
            API["Jetson FastAPI Server<br/>POST /execute_stitch & /stop"]
        end

        MASTER <--> MB
        SLAVE <--> SB
        MB --> TM --> SB
        SB --> SM
        SM --> SB

        CAM -- "/camera/image_raw<br/>/camera/camera_info" --> PRE
        CAM -- "/camera/image_raw" --> CAMENC
        PRE --> SCLI --> VAL
        VAL -- "/vision/ai_observation" --> WSR
        VAL -- "/vision/mask_image & /edges_image<br/>(exact source stamp)" --> CAMENC
        VAL -- "/vision/target_points<br/>(operator_approved=False)" --> SM

        SB -- "/physical_slave/telemetry" --> CONV --> WSR
        SM -- "/hardware/safety_state*" --> INC --> WSR
        CAMENC --> WSR
        WSR -- "ROS2StopAdapter &<br/>ROS2ExecutionAdapter" --> SM
        API -- "Shared Safety Adapters" --> SM
    end

    subgraph SPARK["NVIDIA Spark (100.75.244.79 / spark-20d1)"]
        SAPI["Vision AI Inference API /<br/>FastAPI Adapter (:8100)<br/>GET /health, /model/info<br/>POST /predict"]
        GPU["Existing Trained Model<br/>(GPU Hosted — Never on Jetson)"]
        SAPI <--> GPU
    end

    subgraph IMAD["Imad's PC (100.74.181.15)"]
        IGW["FastAPI Gateway (:8000)<br/>WS /ws/robot | WS /ws/twin<br/>GET /api/health"]
        IDASH["Dashboard & 3D Digital Twin"]
        IGW <--> IDASH
    end

    SCLI <== "Tailscale Direct WireGuard<br/>(Measured 12 ms RTT)" ==> SAPI
    WSR <== "Tailscale Encrypted Overlay<br/>ws://100.74.181.15:8000/ws/robot" ==> IGW
    IGW -. "Optional HTTP Commands" .-> API
```

---

## 2. Priority Isolation Inside `/ws/robot`

To ensure large 640×480 camera frames never delay 20 Hz physical joint telemetry or `emergency_stop` confirmations:

```mermaid
flowchart TD
    P0["Priority 0 (Bounded FIFO, Always Flushed First)<br/>stop_confirmed | stitch_done | incident | ping (15 s)"]
    P1["Priority 1 (Latest-Value Slot, 20 Hz)<br/>joints (rad/deg, single gearbox reduction, freshness-checked)"]
    P2A["Priority 2A (Latest-Value Slot, <= 5 Hz)<br/>ai (validated observation OR explicit valid=false invalidation)"]
    P2B["Priority 2B (Latest-Value Slot, 2-3 Hz, <= 256 KiB)<br/>camera (same-stamp RGB JPEG + optional mask/edges PNG)"]
    SOCK["Single Persistent WebSocket (/ws/robot)<br/>Bounded Exponential Backoff Reconnect"]

    P0 --> SOCK
    P1 --> SOCK
    P2A --> SOCK
    P2B --> SOCK
```

---

## 3. Calibrated RGB Pixel-to-3D Pipeline (Zero Fabricated Depth)

```mermaid
flowchart LR
    PX["Spark Pixel Output<br/>Entry E(u,v) & Exit X(u,v)"]
    UNDIST["cv2.undistortPoints(K, D)<br/>Normalized Camera Ray d_cam"]
    PLANE["Ray-Plane Intersection<br/>T_support_camera & z = support_plane_z_m<br/>Reject parallel / behind-camera / out-of-pad"]
    SEP["Separate 3D Points in support Frame<br/>entry_support_m & exit_support_m<br/>Real px_to_mm, spacing_mm, margin_mm"]
    TF2["ROS 2 TF2 Lookup<br/>support -> base_link"]
    OUT1["/vision/target_points<br/>SuturingPointPair (entry + exit, operator_approved=False)"]
    OUT2["/vision/ai_observation<br/>Dashboard AI JSON -> /ws/robot type='ai'"]

    PX --> UNDIST --> PLANE --> SEP --> TF2
    TF2 --> OUT1
    TF2 --> OUT2
```
