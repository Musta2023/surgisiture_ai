"""Bidirectional WebSocket client for Imad's Dashboard `/ws/robot` protocol.

Aligned 1:1 with `doc_mustapha_tailscale_ws.md`:
  - Envelope: `{"type": "<message_type>", "payload": {...}}`
  - Outgoing (Jetson -> Dashboard):
      * `ping`:           `{"type": "ping", "payload": {}}` (every 15 s)
      * `joints`:         `{"type": "joints", "payload": {"position": [6], "unit": "rad"|"deg", "gripper": float}}`
      * `ai`:             `{"type": "ai", "payload": {...}}`
      * `camera`:         `{"type": "camera", "payload": {...}}`
      * `incident`:       `{"type": "incident", "payload": {...}}`
      * `stitch_done`:    `{"type": "stitch_done", "payload": {"stitch_id", "status", "ok", ...}}`
      * `stop_confirmed`: `{"type": "stop_confirmed", "payload": {"confirmed": bool, "motif": str}}`
  - Incoming (Dashboard -> Jetson):
      * `welcome`:        `{"type": "welcome", "payload": {"run_id", "stitch_id", "nb_points", "pairs", "auth", "stop"}}`
      * `ack`:            `{"type": "ack", "event": "joints", "ok": true}` (supports flat OR nested payload)
      * `pong`:           `{"type": "pong", "ts": "..."}` (supports flat OR nested payload)
      * `execute_stitch`: `{"type": "execute_stitch", "payload": {"run_id", "stitch_id", "pair": {"E", "X"}, "duration_s"}}`
                          (also accepts REST-style `entry`/`exit`; CANNOT bypass 3-DOF physical safety lockout!)
      * `emergency_stop`: `{"type": "emergency_stop", "payload": {"run_id", "stitch_id", "reason", "ts"}}`

Isolation guarantees:
  - Priority 0 (`stop_confirmed`, `stitch_done`, `incident`, `ping`) and Priority 1
    (20 Hz `joints`) ALWAYS preempt Priority 2 (`ai`, `camera`) so large image
    frames NEVER delay joint telemetry or emergency stop handling.
  - Bounded exponential backoff reconnection with jitter on Wi-Fi/Tailscale drops.
  - Never automatically resumes physical robot motion after reconnection.
"""

from __future__ import annotations

import asyncio
from collections import deque
import json
import logging
import random
import threading
import time
from typing import Any, Callable, Deque, Dict, Optional, Tuple

from websockets.asyncio.client import connect as ws_connect
from websockets.exceptions import ConnectionClosed

from surgisuture_dashboard_bridge.config import BridgeConfig
from surgisuture_dashboard_bridge.health_monitor import CommunicationHealthMonitor
from surgisuture_dashboard_bridge.ros2_execution_adapter import ROS2ExecutionAdapter
from surgisuture_dashboard_bridge.ros2_stop_adapter import ROS2StopAdapter
from surgisuture_dashboard_bridge.schemas import (
    ExecuteStitchRequest,
    RobotAIMessage,
    RobotCameraMessage,
    RobotIncidentMessage,
    RobotIncomingEnvelope,
    RobotJointsMessage,
    RobotPingMessage,
    RobotStitchDoneMessage,
    RobotStitchDonePayload,
    RobotStopConfirmedMessage,
    RobotStopConfirmedPayload,
    StitchPoint3DM,
)

logger = logging.getLogger(__name__)


def _parse_ws_execute_stitch_request(payload: Dict[str, Any]) -> Tuple[Optional[ExecuteStitchRequest], str, int]:
    """Parse BOTH doc_mustapha_tailscale_ws.md (`pair`, `duration_s`) AND REST (`entry`, `exit`) formats."""
    run_id = str(payload.get('run_id') or f'ws-run-{int(time.time())}')
    try:
        stitch_id = max(1, int(payload.get('stitch_id', 1)))
    except (TypeError, ValueError):
        stitch_id = 1

    # Format A: REST-style explicit 3D entry/exit
    if isinstance(payload.get('entry'), dict) and isinstance(payload.get('exit'), dict):
        try:
            req = ExecuteStitchRequest.model_validate({
                'run_id': run_id,
                'stitch_id': stitch_id,
                'entry': payload['entry'],
                'exit': payload['exit'],
            })
            return req, run_id, stitch_id
        except Exception:
            return None, run_id, stitch_id

    # Format B: doc_mustapha_tailscale_ws.md (`pair`: {target_support_m / entry / exit / E / X})
    pair = payload.get('pair') if isinstance(payload.get('pair'), dict) else {}
    target = pair.get('target_support_m') if isinstance(pair.get('target_support_m'), dict) else None
    if target and all(k in target for k in ('x', 'y', 'z')):
        try:
            pt = StitchPoint3DM(x_m=float(target['x']), y_m=float(target['y']), z_m=float(target['z']))
            return ExecuteStitchRequest(run_id=run_id, stitch_id=stitch_id, entry=pt, exit=pt), run_id, stitch_id
        except Exception:
            return None, run_id, stitch_id

    # If pair only carries pixel E/X without metric 3D coordinates, still synthesize placeholder
    # ONLY so physical commissioning guard can inspect run_id/stitch_id cleanly; in sim mode reject if no 3D!
    return None, run_id, stitch_id


class WebSocketRobotClient:
    """Priority-isolated bidirectional `/ws/robot` WebSocket client."""

    def __init__(
        self,
        config: BridgeConfig,
        health: CommunicationHealthMonitor,
        stop_adapter: ROS2StopAdapter,
        execution_adapter: ROS2ExecutionAdapter,
        on_event: Optional[Callable[[str, Dict[str, Any]], None]] = None,
    ) -> None:
        self._cfg = config
        self._health = health
        self._stop_adapter = stop_adapter
        self._execution_adapter = execution_adapter
        self._on_event = on_event

        self._ws_url = config.resolved_robot_ws_url()

        # Priority 1: latest-value joints slot
        self._pose_lock = threading.Lock()
        self._latest_joints: Optional[RobotJointsMessage] = None
        self._latest_joints_mono: float = 0.0

        # Priority 2: latest-value AI and camera slots (bounded depth 1, never block Priority 0/1)
        self._aux_lock = threading.Lock()
        self._pending_ai: Optional[RobotAIMessage] = None
        self._pending_camera: Optional[RobotCameraMessage] = None

        # Priority 0: high-priority control/incident queue (created on active loop)
        self._loop: Optional[asyncio.AbstractEventLoop] = None
        self._prio0_queue: Optional[asyncio.Queue[Tuple[str, str]]] = None
        self._stop_event: Optional[asyncio.Event] = None

        # FIFO ping timestamps for RTT measurement (matches flat {"type": "pong", "ts": "..."})
        self._ping_sent_times: Deque[float] = deque(maxlen=32)
        self._last_welcome: Optional[Dict[str, Any]] = None

    @property
    def ws_url(self) -> str:
        return self._ws_url

    def get_last_welcome(self) -> Optional[Dict[str, Any]]:
        return self._last_welcome

    def update_latest_joints(
        self,
        message: RobotJointsMessage,
        received_mono: Optional[float] = None,
    ) -> None:
        """Thread-safe O(1) latest-value joint update called from ROS 2 callbacks."""
        now = time.monotonic() if received_mono is None else float(received_mono)
        with self._pose_lock:
            self._latest_joints = message
            self._latest_joints_mono = now

    def enqueue_ai(self, message: RobotAIMessage) -> None:
        """Thread-safe O(1) latest-value AI observation update."""
        with self._aux_lock:
            self._pending_ai = message

    def enqueue_camera(self, message: RobotCameraMessage) -> None:
        """Thread-safe O(1) latest-value camera frame update."""
        with self._aux_lock:
            self._pending_camera = message

    def enqueue_incident(self, message: RobotIncidentMessage) -> None:
        """Thread-safe Priority 0 enqueue for hardware/safety incidents."""
        self._enqueue_prio0('incident', message.model_dump_json(exclude_none=True))

    def _enqueue_prio0(self, msg_type: str, raw_json: str) -> None:
        loop = self._loop
        q = self._prio0_queue
        if loop is None or q is None or loop.is_closed():
            return

        def _put() -> None:
            if q.full():
                try:
                    q.get_nowait()
                    q.task_done()
                except asyncio.QueueEmpty:
                    pass
            try:
                q.put_nowait((msg_type, raw_json))
            except asyncio.QueueFull:
                pass

        loop.call_soon_threadsafe(_put)

    def _get_fresh_joints(self) -> Optional[RobotJointsMessage]:
        now = time.monotonic()
        with self._pose_lock:
            if self._latest_joints is None:
                return None
            if (now - self._latest_joints_mono) > self._cfg.telemetry_stale_timeout_s:
                return None
            return self._latest_joints

    def _pop_pending_ai(self) -> Optional[RobotAIMessage]:
        with self._aux_lock:
            msg = self._pending_ai
            self._pending_ai = None
            return msg

    def _pop_pending_camera(self) -> Optional[RobotCameraMessage]:
        with self._aux_lock:
            msg = self._pending_camera
            self._pending_camera = None
            return msg

    def request_stop(self) -> None:
        if self._loop is not None and self._stop_event is not None and not self._loop.is_closed():
            self._loop.call_soon_threadsafe(self._stop_event.set)

    async def _send_raw(self, ws: Any, msg_type: str, raw_json: str) -> None:
        nbytes = len(raw_json.encode('utf-8'))
        try:
            await asyncio.wait_for(ws.send(raw_json), timeout=self._cfg.ws_connect_timeout_s)
            self._health.record_ws_tx(ok=True, msg_type=msg_type, payload_bytes=nbytes)
        except ConnectionClosed:
            raise
        except Exception as exc:
            self._health.record_ws_tx(ok=False, error=str(exc), msg_type=msg_type)
            raise

    async def run(self) -> None:
        """Main reconnection supervisor loop for `/ws/robot`."""
        self._loop = asyncio.get_running_loop()
        self._stop_event = asyncio.Event()
        self._prio0_queue = asyncio.Queue(maxsize=32)
        self._health.set_ws_transport('robot')

        backoff = self._cfg.ws_backoff_min_s
        headers: Dict[str, str] = {}
        if self._cfg.dashboard_api_token:
            headers['Authorization'] = f'Bearer {self._cfg.dashboard_api_token}'

        logger.info(
            'WebSocketRobotClient starting -> %s (joints=%.1f Hz unit=%s, heartbeat=%.1f s)',
            self._ws_url,
            self._cfg.telemetry_rate_hz,
            self._cfg.ws_robot_joints_unit,
            self._cfg.ws_app_heartbeat_s,
        )

        while not self._stop_event.is_set():
            try:
                async with ws_connect(
                    self._ws_url,
                    additional_headers=headers or None,
                    open_timeout=self._cfg.ws_connect_timeout_s,
                    ping_interval=self._cfg.ws_ping_interval_s,
                    ping_timeout=self._cfg.ws_ping_timeout_s,
                    close_timeout=2.0,
                    max_size=4 * 1024 * 1024,
                    max_queue=32,
                ) as ws:
                    self._health.record_ws_connected()
                    self._ping_sent_times.clear()
                    backoff = self._cfg.ws_backoff_min_s
                    logger.info('Connected to Dashboard /ws/robot: %s', self._ws_url)

                    tx_task = asyncio.create_task(self._tx_loop(ws), name='ws_robot_tx')
                    rx_task = asyncio.create_task(self._rx_loop(ws), name='ws_robot_rx')
                    hb_task = asyncio.create_task(self._heartbeat_loop(), name='ws_robot_hb')
                    stop_task = asyncio.create_task(self._stop_event.wait(), name='ws_robot_stop')

                    done, pending = await asyncio.wait(
                        {tx_task, rx_task, hb_task, stop_task},
                        return_when=asyncio.FIRST_COMPLETED,
                    )
                    for task in pending:
                        task.cancel()
                    await asyncio.gather(*pending, return_exceptions=True)

                    for task in done:
                        if task is not stop_task:
                            exc = task.exception()
                            if exc is not None:
                                raise exc

                    if self._stop_event.is_set():
                        await ws.close(code=1000, reason='Bridge shutdown')
                        break

            except asyncio.CancelledError:
                break
            except Exception as exc:
                err_text = f'{type(exc).__name__}: {exc}'
                self._health.record_ws_disconnected(err_text)
                if self._stop_event.is_set():
                    break
                jitter = random.uniform(0.0, min(0.5, backoff * 0.25))
                sleep_s = min(self._cfg.ws_backoff_max_s, backoff) + jitter
                logger.warning(
                    'Dashboard /ws/robot disconnected (%s); reconnecting in %.2f s',
                    err_text,
                    sleep_s,
                )
                try:
                    await asyncio.wait_for(self._stop_event.wait(), timeout=sleep_s)
                except asyncio.TimeoutError:
                    pass
                backoff = min(self._cfg.ws_backoff_max_s, backoff * 2.0)

        self._health.record_ws_disconnected('stopped')
        logger.info('WebSocketRobotClient stopped cleanly.')

    async def _heartbeat_loop(self) -> None:
        assert self._stop_event is not None
        interval = max(1.0, float(self._cfg.ws_app_heartbeat_s))
        while not self._stop_event.is_set():
            self._ping_sent_times.append(time.monotonic())
            # Exact doc_mustapha_tailscale_ws.md ping envelope: {"type": "ping", "payload": {}}
            ping_msg = RobotPingMessage(type='ping', payload={})
            self._enqueue_prio0('ping', ping_msg.model_dump_json())
            try:
                await asyncio.wait_for(self._stop_event.wait(), timeout=interval)
            except asyncio.TimeoutError:
                pass

    async def _flush_prio0(self, ws: Any) -> int:
        assert self._prio0_queue is not None
        sent = 0
        while not self._prio0_queue.empty():
            msg_type, raw_json = self._prio0_queue.get_nowait()
            try:
                await self._send_raw(ws, msg_type, raw_json)
                sent += 1
            finally:
                self._prio0_queue.task_done()
        return sent

    async def _tx_loop(self, ws: Any) -> None:
        assert self._stop_event is not None
        joint_period = 1.0 / max(1.0, float(self._cfg.telemetry_rate_hz))
        cam_period = 1.0 / max(0.2, float(self._cfg.camera_rate_hz))
        next_joint_tick = time.monotonic()
        last_cam_tx = 0.0

        while not self._stop_event.is_set():
            await self._flush_prio0(ws)

            now = time.monotonic()
            if now >= next_joint_tick:
                next_joint_tick = max(now, next_joint_tick + joint_period)
                joints_msg = self._get_fresh_joints()
                if joints_msg is not None:
                    await self._send_raw(ws, 'joints', joints_msg.model_dump_json())
                await self._flush_prio0(ws)

            ai_msg = self._pop_pending_ai()
            if ai_msg is not None:
                await self._send_raw(ws, 'ai', ai_msg.model_dump_json(exclude_none=True))
                await self._flush_prio0(ws)

            assert self._prio0_queue is not None
            if self._prio0_queue.empty() and (time.monotonic() - last_cam_tx) >= cam_period:
                cam_msg = self._pop_pending_camera()
                if cam_msg is not None:
                    raw_cam = cam_msg.model_dump_json(exclude_none=True)
                    if len(raw_cam.encode('utf-8')) <= self._cfg.ws_camera_max_bytes:
                        await self._send_raw(ws, 'camera', raw_cam)
                        last_cam_tx = time.monotonic()
                    else:
                        logger.warning(
                            'Dropped oversized /ws/robot camera frame (%d bytes > limit %d bytes) '
                            'to protect joint telemetry and stop latency.',
                            len(raw_cam),
                            self._cfg.ws_camera_max_bytes,
                        )

            sleep_s = min(0.01, max(0.002, next_joint_tick - time.monotonic()))
            await asyncio.sleep(sleep_s)

    async def _rx_loop(self, ws: Any) -> None:
        assert self._stop_event is not None
        command_tasks: set[asyncio.Task] = set()
        try:
            async for raw_msg in ws:
                if self._stop_event.is_set():
                    break
                if isinstance(raw_msg, bytes):
                    raw_msg = raw_msg.decode('utf-8', errors='replace')
                try:
                    parsed = json.loads(raw_msg)
                except json.JSONDecodeError:
                    logger.debug('Ignoring non-JSON message on /ws/robot')
                    continue
                if not isinstance(parsed, dict) or 'type' not in parsed:
                    continue

                try:
                    env = RobotIncomingEnvelope.model_validate(parsed)
                except Exception:
                    continue

                mtype = env.type.strip()
                payload = env.payload if isinstance(env.payload, dict) else {}
                self._health.record_ws_rx_message(mtype)

                if mtype == 'welcome':
                    self._last_welcome = payload
                    logger.info('Received /ws/robot welcome: %s', payload)
                elif mtype == 'ack':
                    # Handles BOTH flat {"type":"ack","event":"joints","ok":true} AND nested payload
                    ack_ok = env.ok if env.ok is not None else payload.get('ok', True)
                    ack_ev = env.event or payload.get('event') or payload.get('for_type')
                    if ack_ok is False:
                        logger.warning('Dashboard /ws/robot NACK received (event=%s): %s', ack_ev, parsed)
                elif mtype == 'pong':
                    # Handles BOTH flat {"type":"pong","ts":"..."} AND nested payload
                    if self._ping_sent_times:
                        sent_t = self._ping_sent_times.popleft()
                        rtt_ms = (time.monotonic() - sent_t) * 1000.0
                        self._health.record_ws_rtt_ms(rtt_ms)
                elif mtype == 'execute_stitch':
                    t = asyncio.create_task(self._handle_execute_stitch(payload))
                    command_tasks.add(t)
                    t.add_done_callback(command_tasks.discard)
                elif mtype == 'emergency_stop':
                    t = asyncio.create_task(self._handle_emergency_stop(payload))
                    command_tasks.add(t)
                    t.add_done_callback(command_tasks.discard)
                else:
                    logger.debug('Unhandled /ws/robot message type=%s', mtype)

                if self._on_event is not None:
                    try:
                        event_data = payload if payload else {k: v for k, v in parsed.items() if k != 'type'}
                        self._on_event(mtype, event_data)
                    except Exception as exc:
                        logger.warning('Robot WS event observer error: %s', exc)
        finally:
            for t in list(command_tasks):
                t.cancel()
            if command_tasks:
                await asyncio.gather(*command_tasks, return_exceptions=True)

    async def _handle_execute_stitch(self, payload: Dict[str, Any]) -> None:
        """Route WS execute_stitch through ROS2ExecutionAdapter (CANNOT bypass 3-DOF lockout!)."""
        req, run_id, stitch_id = _parse_ws_execute_stitch_request(payload)

        # Unconditional 3-DOF physical safety lockout checked FIRST regardless of payload coordinate format!
        if not self._execution_adapter.is_simulation_execution_enabled:
            self._health.record_execute_request(rejected=True)
            done_payload = RobotStitchDonePayload(
                stitch_id=stitch_id,
                status='refuse_commissioning_3dof',
                ok=False,
                run_id=run_id,
                collision=False,
                arret_confirme=False,
            )
            self._enqueue_prio0(
                'stitch_done',
                RobotStitchDoneMessage(payload=done_payload).model_dump_json(exclude_none=True),
            )
            return

        if req is None:
            self._health.record_execute_request(rejected=True)
            done_payload = RobotStitchDonePayload(
                stitch_id=stitch_id,
                status='coordonnees_3d_manquantes',
                ok=False,
                run_id=run_id,
                collision=False,
                arret_confirme=False,
            )
            self._enqueue_prio0(
                'stitch_done',
                RobotStitchDoneMessage(payload=done_payload).model_dump_json(exclude_none=True),
            )
            return

        _http_code, resp = await self._execution_adapter.execute_stitch(req)
        done_payload = RobotStitchDonePayload.from_execute_response(resp)
        self._enqueue_prio0(
            'stitch_done',
            RobotStitchDoneMessage(payload=done_payload).model_dump_json(exclude_none=True),
        )

    async def _handle_emergency_stop(self, payload: Dict[str, Any]) -> None:
        """Route WS emergency_stop through ROS2StopAdapter and reply with exact doc format."""
        reason = str(payload.get('reason') or "Arrêt d'urgence reçu via /ws/robot").strip()
        try:
            resp = await self._stop_adapter.request_stop(reason)
            confirmed = bool(resp.arret_confirme)
            motif = (
                f'Arrêt ROS 2 confirmé ({self._cfg.stop_strategy})'
                if confirmed
                else 'Arrêt ROS 2 NON confirmé (superviseur sécurité hors ligne ou timeout)'
            )
        except Exception as exc:
            logger.error('Error handling /ws/robot emergency_stop: %s', exc)
            confirmed = False
            motif = f'Erreur arrêt ROS 2: {exc}'

        reply = RobotStopConfirmedMessage(
            type='stop_confirmed',
            payload=RobotStopConfirmedPayload(confirmed=confirmed, motif=motif),
        )
        self._enqueue_prio0('stop_confirmed', reply.model_dump_json())
