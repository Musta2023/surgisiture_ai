# SURGISUTURE AI — Complete Phase 2 API Endpoint Reference

Covers:
1. Bidirectional Dashboard WebSocket `/ws/robot` (Primary — Imad's PC `100.74.181.15:8000`)
2. Legacy Dashboard WebSocket `/ws/twin` & REST `/api/ingest/*`
3. Jetson FastAPI Command Server (`POST /execute_stitch`, `POST /stop`, `GET /health`, `GET /status`)
4. NVIDIA Spark Vision AI Inference Adapter (`100.75.244.79:8100`: `GET /health`, `GET /model/info`, `POST /predict`)

---

## 1. Latest Bidirectional Dashboard WebSocket: `WS /ws/robot`

- **URL**: `ws://100.74.181.15:8000/ws/robot` (configurable via `DASHBOARD_ROBOT_WS_URL`; supports `wss://`)
- **Envelope**: `{"type": "<message_type>", "payload": {...}}`

### Outgoing (Jetson -> Dashboard)

| `type` | Rate / Trigger | Priority | Payload Structure |
|---|---|---:|---|
| `joints` | `20 Hz` (fresh physical Slave feedback only) | P1 | `{"position": [q1..q6], "unit": "rad", "gripper": 0.0}` (`J1=1:1`, `J2=4:1`, `J3=7:1`, inactive `J4-J6=0.0`) |
| `ai` | Up to `5 Hz` on `/vision/ai_observation` | P2A | Full `VisionAIIngestPayload` when valid, OR `{"obs_key": "...", "valid": false, "pairs": [], "reject_reasons": [...]}` when invalid/Spark offline |
| `camera` | `2-3 Hz` (same-frame RGB + mask + edges) | P2B | `{"source": "rgb", "image_ref": "...", "calibration_id": "...", "calibration_state": "...", "fps": ..., "resolution": {"w": 640, "h": 480}, "rgb_data_url": "data:image/jpeg;base64,...", "edges_data_url": ..., "mask_data_url": ...}` |
| `incident` | Edge-triggered (`15 s` cooldown) | P0 | `{"type": "...", "gravite": "...", "motif": "...", "action_conseillee": "...", "stitch_id": null}` |
| `ping` | Every `15 s` | P0 | `{}` (`{"type": "ping", "payload": {}}`) |
| `stitch_done` | Reply to `execute_stitch` | P0 | `{"stitch_id": 1, "status": "refuse_commissioning_3dof", "ok": false, "run_id": "...", "collision": false, "arret_confirme": false}` (`erreur_cible_mm` included ONLY when measured) |
| `stop_confirmed` | Reply to `emergency_stop` | P0 | `{"confirmed": true, "motif": "Arrêt ROS 2 confirmé (hold_pose)"}` (ONLY `true` after live ROS 2 controller confirmation!) |

### Incoming (Dashboard -> Jetson)

| `type` | Exact Format (`doc_mustapha_tailscale_ws.md`) & Bridge Handling |
|---|---|
| `welcome` | `{"type": "welcome", "payload": {"run_id", "stitch_id", "nb_points", "pairs", "auth", "stop"}}` — logged & tracked read-only |
| `ack` | `{"type": "ack", "event": "joints", "ok": true}` (flat top-level) — increments `ack_count`, logs warning on `ok: false` |
| `pong` | `{"type": "pong", "ts": "..."}` (flat top-level) — measures real RTT via FIFO ping timestamps (`last_rtt_ms`) |
| `execute_stitch` | `{"type": "execute_stitch", "payload": {"run_id", "stitch_id", "pair": {"E", "X"}, "duration_s"}}` (also accepts `entry`/`exit`) — unconditionally blocked in `physical_3dof` mode, replies `stitch_done` |
| `emergency_stop` | `{"type": "emergency_stop", "payload": {"run_id", "stitch_id", "reason", "ts"}}` — routed to `ROS2StopAdapter` (gravity-safe `hold_pose` or `estop_inhibit`), replies `stop_confirmed` |

---

## 2. Dashboard HTTP Health & Legacy Endpoints

- `GET http://100.74.181.15:8000/api/health` — Live gateway health check.
- `WS ws://100.74.181.15:8000/ws/twin` — Preserved legacy transport (`DASHBOARD_WS_TRANSPORT=twin`).
- `POST /api/ingest/joints`, `/api/ingest/ai`, `/api/ingest/camera`, `/api/ingest/incident` — Preserved legacy REST ingestion client.

---

## 3. Jetson FastAPI Command Server (`http://100.107.26.55:8000`)

Authentication (`REQUIRE_API_AUTH=true`): `Authorization: Bearer <JETSON_API_TOKEN>` or `X-API-Key: <JETSON_API_TOKEN>`.  
Optional network restriction (`REQUIRE_TAILSCALE_SOURCE=true`): strictly allows `100.64.0.0/10`, `fd7a:115c:a1e0::/48`, and loopback.

- `GET /health` — Unauthenticated liveness & mode status (`ws_transport`, `ws_connected`, `telemetry_stale`, `stop_latched`).
- `GET /status` — Authenticated detailed health metrics, bandwidth, RTT, and joint provenance.
- `POST /execute_stitch` — Authenticated; returns `409 Conflict` (`refuse_commissioning_3dof`) during physical 3-DOF commissioning; dispatches to `/suturing/execute_step` only in explicit simulation mode.
- `POST /stop` — Authenticated, idempotent; returns `200 OK` (`arret_confirme: true`) only after confirmed ROS 2 stop, or `503` (`arret_confirme: false`) if unconfirmed.

---

## 4. Audited Live NVIDIA Spark Vision AI Server (`https://spark-20d1.taild68166.ts.net/<SECRET_PREFIX>`)

Audited directly from the running Spark Python `3.11.16` (`BaseHTTP/0.6`) application fronted by Tailscale HTTPS (`HTTP/2`). No model retraining, ONNX export, or server replacement is needed.

- **`POST {base}/session`** -> `200 OK`, returns `{"token": "<session_token>"}` (creates an inference session).
- **`POST {base}/frame/{token}`** -> Raw `image/jpeg` body (max side `<= 512 px`, quality `72–80`). Runs GPU inference synchronously and returns `204 No Content` (`~205–370 ms` warm). Returns `404` if session expired (auto-renewed by `SparkInferenceClient`).
- **`GET {base}/result/{token}`** -> `200 OK` (`~16–60 ms`), returns:
  - Body: `image/jpeg` annotated live prediction preview (Red = inner rim, Green = external rim, Cyan = needle, Magenta = thread).
  - Header `X-Points`: JSON object containing:
    ```json
    {
      "width": 512,
      "height": 384,
      "pairs": [{"id": 1, "entry_px": [145, 174], "exit_px": [144, 171]}],
      "needle_center": {"x": 229, "y": 209},
      "needle_pixels": 965,
      "thread_pixels": 0
    }
    ```
  - **Honesty Note**: `X-Points` does **not** include a `confidence` float or separate binary mask PNG. `surgisuture_vision_remote` keeps `confidence = None` (never fabricated!) and publishes the real overlay image on `/vision/prediction_overlay` and raw structured output on `/vision/spark_raw_points`.
- **Dual Camera Support**:
  - `SPARK_PROTOCOL=spark_live_session` (`camera_acquisition_mode=jetson_rgb`): Jetson Logitech C920 pushes frames via `/session` -> `/frame/{token}` -> `/result/{token}`.
  - `SPARK_PROTOCOL=spark_phone_poll` (`camera_acquisition_mode=spark_stream`): Phone camera streams directly via `{base}/phone/{token}` and Jetson polls `GET {base}/result/{token}` without duplicating camera capture.

### Optional FastAPI M2M Adapter (`http://100.75.244.79:8100`)
Preserved in `spark_adapter/spark_inference_server.py` (`GET /health`, `GET /model/info`, `POST /predict`) if separate raw binary mask/edge PNG or explicit confidence scores are desired in a future iteration.
