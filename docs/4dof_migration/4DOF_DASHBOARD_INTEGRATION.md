# SURGISUTURE AI — 4-DOF Remote Dashboard & Digital Twin Integration Guide

- **Document ID**: `4DOF_DASHBOARD_INTEGRATION.md`
- **Project**: SURGISUTURE AI
- **ROS 2 / Robotics Owner**: Mustapha Laaraj (Jetson Nano — Tailscale `robotaba627@gmail.com`)
- **Dashboard Owner**: Imad (`desktop-d3h1t1j` — Tailscale `100.74.181.15:8000`)
- **Bridge Package**: `src/surgisuture_dashboard_bridge/` (**31/31 automated tests PASSED**)

---

## 1. Summary for the Dashboard Developer

The physical and simulated SURGISUTURE AI arm has migrated from **6-DOF** to **4-DOF + Gripper**:

- **Active arm joints (canonical order)**: `['J1', 'J2', 'J3', 'J6']` (`['joint_1', 'joint_2', 'joint_3', 'joint_6']`)
- **Permanently removed joints**: `J4` (`joint_4`, `link_4`) and `J5` (`joint_5`, `link_5`)
- **Gripper**: Independent actuator (`gripper ∈ [0.0, 1.0]`, NO physical position feedback sensor on hardware!)
- **Backward Compatibility Preserved**: Until you confirm backend & 3D Digital Twin support for the native 4-DOF `twin_pose_v2` message, the Jetson bridge continues transmitting the existing 6-element `/ws/robot`, `/ws/twin`, and `/api/ingest/joints` schemas with `J4` and `J5` held strictly static at `0.0`!

---

## 2. New 4-DOF URDF & 3D Mesh Requirements for the Digital Twin

Authoritative 4-DOF description files in the ROS 2 workspace:
- `src/surgisuture_description/urdf/surgisuture_arm_4dof.urdf` (standalone URDF)
- `src/surgisuture_description/urdf/surgisuture_arm.urdf.xacro` (source Xacro)
- Meshes: `src/surgisuture_description/meshes/*.stl` (**remove `link_4.stl` and `link_5.stl`**; keep `base_link.stl`, `link_1.stl`, `link_2.stl`, `link_3.stl`, `link_6.stl`, `gripper_left_finger.stl`, `gripper_right_finger.stl`)

### Exact 4-DOF Joint Chain, Axes, Offsets & Limits

| Joint | Parent → Child | Origin XYZ (m) | Local Axis | Limits (rad / deg) | Dashboard Sign Alignment | Mechanical Reduction |
|---|---|---|---|---|---|---|
| `joint_1` (`J1`) | `base_link → link_1` | `[0.000000, 0.000000, 0.135000]` | `[0, 0, 1]` | `[-1.5708, +1.5708]` (`±90°`) | `+1.0` | `1:1` direct |
| `joint_2` (`J2`) | `link_1 → link_2` | `[0.000000, 0.000000, 0.000000]` | `[0, 1, 0]` | `[-1.5708, +1.5708]` (`±90°`) | `+1.0` | `4:1` planetary |
| `joint_3` (`J3`) | `link_2 → link_3` | `[0.000000, -0.060000, 0.150000]` | `[0, 1, 0]` | `[-1.5708, +2.0944]` (`-90°..+120°`) | **`-1.0`** (verified live on 3D Twin) | `7:1` planetary |
| `joint_6` (`J6`) | `link_3 → link_6` | `[0.122575 + L_ad, 0.0, 0.0]` (`L_ad = 0.0` provisional) | `[1, 0, 0]` | `[-1.5708, +1.5708]` (`±90°`) | `+1.0` (verify visually) | `null` physically (`1:1` sim) |
| `tool0` (TCP) | `link_6 → tool0` (fixed) | `[0.122220, 0.000000, 0.000000]` | — | — | — | — |
| `gripper_left/right` | `link_6 → gripper_*` | `[0.095, ±0.004, 0.0]` | `[0, ±1, 0]` | `[0.0, 0.006]` m (`[0.0, 1.0]` norm) | — | Open-loop (no HW sensor) |

> [!NOTE]
> All transmitted angles are **already-converted robot articulation angles** (gearbox reductions `1:1`, `4:1`, `7:1` applied **once** on the Jetson from physical MG996R analog feedback). The Dashboard must NEVER divide by gear ratios again, and must NEVER animate the Twin from Master commands.

---

## 3. Existing Backward-Compatible WebSocket & REST Contracts (ACTIVE NOW)

### 3.1 Primary Bidirectional Transport: `ws://100.74.181.15:8000/ws/robot` (20 Hz)

```json
{
  "type": "joints",
  "payload": {
    "position": [0.1745, 0.0873, -0.1396, 0.0, 0.0, 0.4363],
    "unit": "rad",
    "gripper": 0.0
  }
}
```

- Array ordering: **`[J1, J2, J3, 0.0 (removed J4), 0.0 (removed J5), J6]`**
- `position[3]` (`J4`) and `position[4]` (`J5`) are **static compatibility placeholders (`0.0`)** — they NEVER carry physical measurements and NEVER generate artificial motion.
- `position[5]` (`J6`) carries real measured angles once J6 is commissioned (or live simulation angles in Gazebo), and stays at `0.0` while J6's physical gear ratio is unconfirmed (`null`).
- `gripper`: `0.0` (neutral unavailable placeholder on physical hardware; `[0.0, 1.0]` live jaw opening in Gazebo simulation).

### 3.2 Legacy WebSocket Transport: `ws://100.74.181.15:8000/ws/twin` (Configurable Legacy)

```json
{
  "type": "twin_pose",
  "payload": {
    "joints_deg": [10.0, 5.0, -8.0, 0.0, 0.0, 25.0],
    "gripper": 0.0,
    "suture_progress": 0.0
  }
}
```

### 3.3 REST Fallback / State Updates: `POST /api/ingest/joints`

```json
{
  "position": [10.0, 5.0, -8.0, 0.0, 0.0, 25.0],
  "unit": "deg",
  "gripper": 0.0,
  "suture_progress": 0.0,
  "arm_state_label": "Commissioning 4-DOF — Téléopération Maître-Esclave",
  "stamp": "2026-12-16T16:40:00Z"
}
```

---

## 4. Proposed Versioned Native 4-DOF API (`twin_pose_v2`)

Implemented and Pydantic-validated in [`src/surgisuture_dashboard_bridge/surgisuture_dashboard_bridge/schemas.py`](../../src/surgisuture_dashboard_bridge/surgisuture_dashboard_bridge/schemas.py), **STRICTLY DISABLED BY DEFAULT (`enable_twin_pose_v2: false`)** until Imad confirms backend support:

```json
{
  "type": "twin_pose_v2",
  "payload": {
    "robot_model": "surgisuture_4dof",
    "arm_dof": 4,
    "joint_names": ["J1", "J2", "J3", "J6"],
    "joints_deg": [10.0, 5.0, -8.0, 25.0],
    "feedback_source": "servo_shaft_derived",
    "gripper": 0.0,
    "gripper_source": "unavailable",
    "suture_progress": 0.0
  }
}
```

- `feedback_source`: `"servo_shaft_derived"` | `"physical_urdf_joint_state"` | `"simulation_joint_state"`
- `gripper_source`: `"unavailable"` | `"commanded"` | `"estimated"` | `"simulation"`
- Eliminates removed `J4`/`J5` placeholders once the 3D Twin loads the 4-DOF mesh/URDF!

---

## 5. Safety, Staleness, and Tailscale Roaming

- **Stale-Data Handling**: If physical Slave feedback is older than `telemetry_stale_timeout_s` (`1.0 s`) or invalid (`NaN`), the bridge pauses pose streaming, preserves the last valid pose on the Twin, and updates `arm_state_label` to `"Télémétrie obsolète — dernière pose conservée"`.
- **Execution Lock**: Both `POST /execute_stitch` and `/ws/robot` `execute_stitch` return `HTTP 409` / `ok=false` whenever `robot_mode` is `physical_3dof` or `physical_4dof`.
- **Authenticated Software Stop**: `POST /stop` and `/ws/robot` `emergency_stop` forward to ROS 2 `hardware_safety_manager` and return `arret_confirme=true` ONLY after live Slave telemetry confirms stopped/stationary state (`< 1.5 deg/s` or disarmed).
- **Network Independence**: All endpoints use configurable Tailscale IPs/MagicDNS (`DASHBOARD_BASE_URL`, `DASHBOARD_ROBOT_WS_URL`) with bounded exponential backoff reconnection (`0.5 s → 15.0 s`) and 15 s heartbeat, remaining operational across Wi-Fi network changes without port forwarding.
