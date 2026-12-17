# SURGISUTURE AI — 4-DOF Robotic System Architecture

- **Document ID**: `4DOF_ROBOT_ARCHITECTURE.md`
- **Project**: SURGISUTURE AI
- **Responsible Engineer**: Mustapha Laaraj
- **Architecture Identifier**: `surgisuture_4dof` (`J1 → J2 → J3 → J6 → Gripper`)
- **Removed DOFs**: `J4` (`joint_4`, `link_4`) and `J5` (`joint_5`, `link_5`) — permanently removed; `J6` retains its original identifier (`joint_6`)
- **ROS 2 Distribution**: ROS 2 Jazzy Jalisco on NVIDIA Jetson Nano (`aarch64`)
- **Single Source of Truth**: [`src/surgisuture_bringup/config/robot_config.yaml`](../../src/surgisuture_bringup/config/robot_config.yaml)

---

## 1. Mechanical & Kinematic Summary

| Joint ID | URDF Name | Function | Axis (Local) | Mechanical Transmission | Physical Commissioning State |
|---|---|---|---|---|---|
| **J1** | `joint_1` | Base rotation | `(0, 0, 1)` Z | `1:1` direct drive | Active (J1 37-pt cal validated `R²=0.99943`) |
| **J2** | `joint_2` | Shoulder pitch | `(0, 1, 0)` Y | `4:1` planetary (20T/60T) | Active (gravity-loaded, `HOLD_CURRENT_POSE`) |
| **J3** | `joint_3` | Elbow pitch | `(0, 1, 0)` Y | `7:1` planetary (12T/72T) | Active (gravity-loaded, `HOLD_CURRENT_POSE`) |
| **J6** | `joint_6` | End-effector roll | `(1, 0, 0)` X | **`null`** (physical unconfirmed; sim `1:1`) | **LOCKED** until gear ratio & per-joint cal confirmed |
| **Gripper** | `gripper_left/right_finger_joint` | Needle grasping & release | `±(0, 1, 0)` prismatic | Crank-slider (open-loop, NO feedback sensor) | **LOCKED** (independent actuator, NOT an arm DOF) |

> [!IMPORTANT]
> `J4` and `J5` are permanently removed from the URDF, `ros2_control`, MoveIt SRDF, Gazebo controllers, 4-DOF kinematics, and canonical `/joint_states`. Historical 6-DOF assets are archived untouched under `src/surgisuture_description/urdf/legacy_6dof/` and `firmware/ESP32_*_3DOF/`.

---

## 2. Complete ROS 2 Node Graph & Distributed System Architecture

```mermaid
flowchart LR
  subgraph HW_MASTER["Physical Master Arm (ESP32 Master /dev/ttyUSB0)"]
    POTS["4x Potentiometers: J1(GPIO34), J2(GPIO35), J3(GPIO32), J6(GPIO25)"]
    FW_M["ESP32_Master_4DOF (M4DOF_2.0.0)\n50 Hz CRC16-CCITT, NVS HOME"]
    POTS --> FW_M
  end

  subgraph JETSON["NVIDIA Jetson Nano — ROS 2 Jazzy"]
    MB["physical_master_serial_bridge"]
    SB["physical_slave_serial_bridge"]
    SM["hardware_safety_manager\n(13-State Safety FSM)"]
    TM["physical_teleop_mapper\n(1:1 Articulation Mapping)"]
    TL["physical_telemetry_logger\n(50 Hz CSV)"]
    ER["surgisuture_episode_recorder\n(20 Hz lerobot_v3_4dof)"]
    RSP["robot_state_publisher\n(4-DOF URDF / TF2)"]
    DB["surgisuture_dashboard_bridge\n(Asyncio WS + REST + FastAPI)"]
    VR["surgisuture_vision_remote\n(4-DOF Reachability Validator)"]

    FW_M -- "USB Serial 115200\n$MASTER_STATE (18 fields)" --> MB
    MB -- "/physical_master/state" --> TM
    MB -- "/hardware/esp32_master/status" --> SM
    SB -- "/physical_slave/telemetry" --> TM
    SB -- "/physical_slave/telemetry" --> SM
    SB -- "/physical_slave/telemetry" --> DB
    SB -- "/physical_slave/joint_states" --> RSP
    SM -- "/hardware/safety_state_detail" --> TM
    SM -- "/hardware/safety_state_detail" --> DB
    TM -- "/physical_slave/command_deg" --> SB
    SB -- "/physical_slave/telemetry" --> TL
    SB -- "/physical_slave/telemetry" --> ER
    VR -- "/vision/ai_observation" --> DB
    VR -- "/vision/prediction_overlay" --> DB
  end

  subgraph HW_SLAVE["Physical Slave Arm (ESP32 Slave /dev/ttyUSB1)"]
    FW_S["ESP32_Slave_PCA9685_4DOF (S4DOF_2.0.0)\n500 Hz Quiet-Valley + 3rd-Order S-Curve"]
    PCA["PCA9685 (I2C 0x40, 50 Hz)\nCH0=J1, CH1=J2, CH2=J3, CH3=J6, CH4=Gripper"]
    FB["Analog Feedback ADCs\nJ1=26, J2=25, J3=33, J6=32 (Gripper: NONE)"]
    SB -- "USB Serial 115200\n$SLAVE_COMMAND (CRC16)" --> FW_S
    FW_S -- "$SLAVE_FEEDBACK (50 Hz)" --> SB
    FW_S -- "I2C SDA=21 SCL=22" --> PCA
    FB --> FW_S
  end

  subgraph TAILNET["Encrypted Tailscale Overlay (Wi-Fi Roaming Independent)"]
    SPARK["NVIDIA Spark (100.75.244.79)\nRemote U-Net++ Vision AI GPU"]
    IMAD["Remote Dashboard PC (100.74.181.15:8000)\nFastAPI Gateway + 3D Digital Twin"]
    VR <-- "HTTPS / Tailscale Funnel" --> SPARK
    DB <-- "ws://100.74.181.15:8000/ws/robot\n(20 Hz joints, AI, camera, incident)" --> IMAD
    IMAD -- "POST /stop, /execute_stitch\n(Authenticated, Physical=409)" --> DB
  end
```

---

## 3. Canonical 4-DOF TF2 Tree

```mermaid
flowchart TD
  W["world"] --> BL["base_link (fixed)"]
  BL -- "joint_1: revolute Z\nxyz=(0, 0, 0.135) m\n[-90, +90 deg]" --> L1["link_1"]
  L1 -- "joint_2: revolute Y\nxyz=(0, 0, 0) m\n[-90, +90 deg]" --> L2["link_2"]
  L2 -- "joint_3: revolute Y\nxyz=(0, -0.060, 0.150) m\n[-90, +120 deg]" --> L3["link_3"]
  L3 -. "Optional fixed adapter\n(j6_adapter_length_m = 0.0 m provisional)" .-> AD["j6_adapter_link (omitted if L=0)"]
  L3 -- "joint_6: revolute X\nxyz=(0.122575 + L, 0, 0) m\n[-90, +90 deg]" --> L6["link_6"]
  L6 -- "gripper_left_finger_joint\nprismatic +Y [0, 6 mm]" --> GL["gripper_left_finger_link"]
  L6 -- "gripper_right_finger_joint\nprismatic -Y [0, 6 mm]" --> GR["gripper_right_finger_link"]
  L6 -- "tool0_fixed_joint\nxyz=(0.122220, 0, 0) m" --> T0["tool0 (TCP)"]
```

---

## 4. Master–Slave Coordinate Separation & Data Flow

```mermaid
flowchart LR
  M_ADC["Master Potentiometer\n(raw ADC -> mV -> deg)"] --> M_REL["master_delta\n= pot_deg - master_home_deg"]
  M_REL --> SL_J["Slave Articulation Target\nq_target = q_home + dir * gain * master_delta"]
  SL_J --> GEAR_FWD["Single Gearbox Multiply\ntheta_cmd = theta_home + tdir * R * (q_target - q_home)\n(J1:1, J2:4, J3:7, J6:locked until confirmed)"]
  GEAR_FWD --> CLAMP["Dual Clamping\nmin(Permanent Stops, Commissioning Envelope)\n+ Saturation Diagnostics"]
  CLAMP --> SCURVE["ESP32 Slave 3rd-Order\nJerk-Limited S-Curve (50 Hz)"]
  SCURVE --> PWM["PCA9685 PWM Output\n(CH0..CH3; CH4 Gripper independent)"]
  PWM --> SERVO["MG996R Physical Servo\n& Analog Pot Feedback"]
  SERVO --> QV["500 Hz Quiet-Valley\n+ Median + Hampel + Adaptive EMA"]
  QV --> GEAR_INV["Single Gearbox Divide\nq_meas = q_home + tdir * (theta_meas - theta_home) / R"]
  GEAR_INV --> TWIN["/physical_slave/joint_states (rad)\n& Remote 3D Digital Twin (20 Hz)"]
```

---

## 5. Hardware Safety & Emergency Stop Sequence

```mermaid
sequenceDiagram
  participant OP as Operator / Dashboard
  participant DB as Dashboard Bridge (FastAPI / WS)
  participant SM as ROS 2 Hardware Safety Manager
  participant SB as Slave Serial Bridge
  participant ESP as ESP32 Slave (S4DOF_2.0.0)
  participant HW as Independent HW E-Stop (5V Rail)

  Note over ESP,HW: Local hardware E-stop cuts S-100-5 (+5V/20A) independently of Jetson & network.
  OP->>DB: POST /stop (Bearer Token) or WS emergency_stop
  DB->>SM: /commissioning/enable_teleop(False) [hold_pose] OR /commissioning/trigger_estop(True)
  SM->>SB: Freeze setpoint (gravity-safe J2/J3) OR $ESTOP,seq,1*CRC
  SB->>ESP: Framed CRC16 stop command
  ESP-->>SB: $SLAVE_FEEDBACK (state=PAUSED/ESTOP, vel < 1.5 deg/s, pwm=0 or held)
  SB-->>DB: Live /physical_slave/telemetry confirmation
  alt Live telemetry confirms stationary / stopped state within timeout
    DB-->>OP: arret_confirme=true (NEVER auto-resumes!)
  else Telemetry stale or motion not yet confirmed
    DB-->>OP: arret_confirme=false (honest non-confirmation + incident alert)
  end
```

---

## 6. Simulation vs. Physical Isolation Guarantees

1. **Single Serial Owner**: Only `physical_master_serial_bridge` (`/dev/ttyUSB0`) and `physical_slave_serial_bridge` (`/dev/ttyUSB1`) open ESP32 USB ports. Gazebo, Dashboard Bridge, RViz GUI, and Vision AI NEVER open serial ports or command PCA9685.
2. **Gazebo Isolation**: Launching `gazebo.launch.py` or `surgical_training.launch.py` loads `gz_ros2_control` purely in simulation and never spawns any serial node.
3. **Execution Gate**: `POST /execute_stitch` and `/ws/robot` `execute_stitch` unconditionally return `HTTP 409` / `ok=false` (`refuse_commissioning_3dof`) whenever `robot_mode` is `physical_3dof` or `physical_4dof`.
4. **Network Isolation**: All Tailscale WebSocket, REST, camera encoding, and FastAPI server I/O execute in an isolated background asyncio thread (`dashboard_bridge_net`) using bounded queues and latest-value transmission. A disconnected Dashboard or Spark server NEVER stalls the local 50 Hz physical teleoperation loop.
