# SURGISUTURE AI — Dashboard Protocol Compatibility Report (`/ws/robot` vs `/ws/twin` & REST)

**Date**: 2026-12-15  
**Package**: [`surgisuture_dashboard_bridge`](file:///home/team/surgisuture_ws/src/surgisuture_dashboard_bridge)  
**Responsible for ROS 2 & Robotic Integration**: Mustapha Laaraj

---

## 1. Completed Audit of `doc_mustapha_tailscale_ws.md`

Audited against the official specification archived in [`doc_mustapha_tailscale_ws.md`](file:///home/team/surgisuture_ws/docs/dashboard_integration/doc_mustapha_tailscale_ws.md). Six exact wire-level details were identified and aligned 1:1 in [`schemas.py`](file:///home/team/surgisuture_ws/src/surgisuture_dashboard_bridge/surgisuture_dashboard_bridge/schemas.py) and [`ws_robot_client.py`](file:///home/team/surgisuture_ws/src/surgisuture_dashboard_bridge/surgisuture_dashboard_bridge/ws_robot_client.py):

1. **Network Topology Resolution**: Imad shared `desktop-d3h1t1j.taila3e056.ts.net` (`100.74.181.15`) with Tailscale account `robotaba627@gmail.com` (`team.tail7dff67.ts.net`, `100.99.174.18`, added via `sudo tailscale login` while preserving the `yantheone0@gmail.com` profile). NVIDIA Spark Vision AI remains simultaneously reachable over Tailscale Funnel HTTPS (`HTTP/2`).
2. **Flat Server `pong` & `ack` Replies (LIVE VERIFIED)**: Imad's gateway replies with flat top-level JSON (`{"type": "pong", "ts": "..."}` and `{"type": "ack", "event": "joints", "ok": true}`) without a nested `payload` dict. Verified live at `4.28–8.97 ms` RTT.
3. **`ping` Envelope (LIVE VERIFIED)**: Exact `{"type": "ping", "payload": {}}` every `15 s`.
4. **`stop_confirmed` Payload**: Aligned to exact `{"confirmed": bool, "motif": str}` (instead of REST `{"ok", "arret_confirme"}`), while preserving HTTP `POST /stop` returning `{"ok", "arret_confirme"}`.
5. **`stitch_done` Payload**: Aligned to exact `{"stitch_id": int, "status": str, ...}` (English `"status"` key; omits unmeasured `erreur_cible_mm` on rejection rather than fabricating values).
6. **Incoming `execute_stitch` Format**: Supports BOTH Imad's WS payload (`run_id`, `stitch_id`, `pair` (`E`/`X`), `duration_s`) AND REST 3D `entry`/`exit` format, while enforcing the 3-DOF physical safety lockout (`status="refuse_commissioning_3dof"`) **before** coordinate parsing.
7. **Live OpenAPI v0.2.0 Schema Audit (`GET http://100.74.181.15:8000/openapi.json`, 35,322 bytes)**:
   - **Joint order verified** from live `GET /api/snapshot`: `['J1_Pivot', 'J2_Pivot', 'J3_Pivot', 'J4_Pivot', 'J5_Pivot', 'J6_Pivot']` — exact 1:1 match with `JointCoordinateConverter`.
   - **`CameraFramePayload` verified**: `source` enum is `['simulation', 'usb_pc', 'rgb', 'rgbd', 'blender']` (`"rgb"` confirmed valid); `fps` enforces `exclusiveMinimum: 0.0` (or `null`), so [`camera_encoder.py`](file:///home/team/surgisuture_ws/src/surgisuture_dashboard_bridge/surgisuture_dashboard_bridge/camera_encoder.py) and [`schemas.py`](file:///home/team/surgisuture_ws/src/surgisuture_dashboard_bridge/surgisuture_dashboard_bridge/schemas.py) now emit `fps=None` on frame 1 rather than `0.0` (verified `ack ok=true` live!).
   - **`MustaphaAiPayload` & `StitchPair` verified**: `confidence`, `inference_ms`, `px_to_mm`, `target_support_m` are all optional/nullable (`ack ok=true` live for `valid=false, confidence=null`).
   - **`IncidentPayload` strict enums enforced**: Live backend enforces `type` ∈ `{'perception', 'cible', 'refus_operateur', 'delai_depasse', 'annulation', 'collision', 'arret_non_confirme', 'erreur', 'echec', 'statut_inconnu'}` and `gravite` ∈ `{'avertissement', 'critique', None}`. [`schemas.py`](file:///home/team/surgisuture_ws/src/surgisuture_dashboard_bridge/surgisuture_dashboard_bridge/schemas.py) and [`incident_detector.py`](file:///home/team/surgisuture_ws/src/surgisuture_dashboard_bridge/surgisuture_dashboard_bridge/incident_detector.py) were updated to map all ROS 2 hardware faults strictly to these enums while preserving exact fault codes (`[WATCHDOG]`, `[ADC_J2]`, `[TRACKING_ERR]`, `[ESTOP]`, etc.) in `motif`.

---

## 2. Protocol Comparison Matrix

| Dimension | Legacy Transport (`/ws/twin` + REST `/api/ingest/*`) | Latest Bidirectional Protocol (`/ws/robot`) | Bridge Compatibility Strategy |
|---|---|---|---|
| **Endpoint** | `ws://<host>:8000/ws/twin` + HTTP `POST /api/ingest/*` + Jetson HTTP `/execute_stitch`, `/stop` | Single unified bidirectional `ws://<host>:8000/ws/robot` | Configurable single selector `DASHBOARD_WS_TRANSPORT=robot \| twin \| auto` (never runs both WS transports simultaneously!) |
| **Message Envelope** | `{"type": "twin_pose", "payload": {...}}` (WS) + flat JSON bodies (REST) | Uniform `{"type": "<message_type>", "payload": {...}}` for ALL outgoing and incoming messages | Implemented cleanly in [`schemas.py`](file:///home/team/surgisuture_ws/src/surgisuture_dashboard_bridge/surgisuture_dashboard_bridge/schemas.py) and [`ws_robot_client.py`](file:///home/team/surgisuture_ws/src/surgisuture_dashboard_bridge/surgisuture_dashboard_bridge/ws_robot_client.py) |
| **Joint Telemetry Field Names & Units** | `type="twin_pose"`, `payload.joints_deg` (6 floats, deg), `gripper`, `suture_progress` | `type="joints"`, `payload.position` (6 floats), `unit` (`"rad"` default, `"deg"` supported), `gripper` | Reuses exact same `JointCoordinateConverter` (`1:1`, `4:1`, `7:1` applied ONCE); zero double-reduction |
| **Vision AI Observations** | `POST /api/ingest/ai` (`VisionAIIngestPayload`) | `type="ai"` carrying full `VisionAIIngestPayload` when valid OR compact `{"obs_key", "valid": false, "pairs": []}` when invalid/unavailable | Both valid and explicit invalidation observations supported seamlessly via `/vision/ai_observation` |
| **Camera & Segmentation** | `POST /api/ingest/camera` | `type="camera"` carrying `CameraIngestPayload` (honest `source="rgb"`, same-frame stamped RGB JPEG + PNG mask/edges) | Priority-isolated (`Priority 2`) + `ws_camera_max_bytes=262144` guard so images NEVER delay 20 Hz `joints` or `stop_confirmed` |
| **Incidents** | `POST /api/ingest/incident` | `type="incident"` carrying `IncidentIngestPayload` | Sent on `Priority 0` queue via existing deduplicated `IncidentDetector` |
| **Heartbeat & RTT** | WebSocket RFC 6455 control ping/pong only | Protocol ping/pong PLUS application-level `ping` / `pong` every `15 s` | Implemented in `WebSocketRobotClient._heartbeat_loop()` with correlated `seq` RTT tracking |
| **Handshake & Acknowledgements** | Dashboard pushes full `SurgiSnapshot` after updates | Server sends `welcome` on connect and `ack` per message | Tracked in `CommunicationHealthMonitor` (`welcome_received`, `welcome_count`, `ack_count`, `pong_count`) |
| **Remote Stitch Execution** | Dashboard HTTP -> Jetson `POST /execute_stitch` (HTTP `409` in 3-DOF physical mode) | Dashboard WS -> Jetson `execute_stitch`, Jetson replies `stitch_done` | **Routes through exact same `ROS2ExecutionAdapter`** — physical 3-DOF commissioning lockout (`refuse_commissioning_3dof`) CANNOT be bypassed over WebSocket! |
| **Emergency / Software Stop** | Dashboard HTTP -> Jetson `POST /stop` | Dashboard WS -> Jetson `emergency_stop`, Jetson replies `stop_confirmed` | **Routes through exact same `ROS2StopAdapter`** — preserves gravity-safe `hold_pose` default and returns `arret_confirme=true` ONLY after real ROS 2 confirmation! |
| **Health Endpoint** | Probed `/health`, `/openapi.json` | Imad's gateway exposes `GET /api/health` | Updated [`check_dashboard_network.py`](file:///home/team/surgisuture_ws/src/surgisuture_dashboard_bridge/scripts/check_dashboard_network.py) to probe `/api/health`, `/health`, `/openapi.json`, `/ws/robot`, and `/ws/twin` |

---

## 3. Mutual Exclusion & Conflict Prevention

- `BridgeConfig.resolved_ws_transport()` resolves strictly to either `'robot'` OR `'twin'`.
- `DashboardBridgeNode` instantiates **only one** WebSocket client (`self._ws_robot_client` OR `self._ws_twin_client`).
- When `ws_transport == 'robot'`, state-change REST `/api/ingest/joints` pushes are suppressed so `/ws/robot` is the single authoritative robot pose stream (REST fallback activates only if explicitly set to `REST_JOINTS_MODE=fallback` while WS is disconnected).
- Jetson FastAPI HTTP endpoints (`POST /execute_stitch`, `POST /stop`, `GET /health`, `GET /status`) remain active and share the exact same `ROS2StopAdapter` and `ROS2ExecutionAdapter` instances as `/ws/robot`, guaranteeing consistent stop-latch and duplicate `run_id` protection across both HTTP and WebSocket.
