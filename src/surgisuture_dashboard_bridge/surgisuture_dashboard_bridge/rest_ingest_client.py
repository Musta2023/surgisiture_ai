"""Asynchronous bounded-queue REST ingestion client for the remote FastAPI Dashboard.

Supports exact existing Dashboard ingestion endpoints:
  - POST /api/ingest/joints
  - POST /api/ingest/ai
  - POST /api/ingest/camera
  - POST /api/ingest/incident

Design guarantees:
  - Completely decoupled from ROS 2 control callbacks (non-blocking enqueue).
  - Bounded queues prevent unbounded memory growth if the Dashboard is unreachable.
  - Latest-value replacement for high-rate channels (`joints`, `camera`).
  - Strict Pydantic v2 serialization before wire transmission.
"""

from __future__ import annotations

import asyncio
import logging
from typing import Any, Dict, Optional

import httpx

from surgisuture_dashboard_bridge.config import BridgeConfig
from surgisuture_dashboard_bridge.health_monitor import CommunicationHealthMonitor
from surgisuture_dashboard_bridge.schemas import (
    CameraIngestPayload,
    IncidentIngestPayload,
    RestJointsIngestPayload,
    VisionAIIngestPayload,
)

logger = logging.getLogger(__name__)


class RestIngestClient:
    """Async httpx client dispatching validated payloads to Dashboard REST ingest routes."""

    def __init__(
        self,
        config: BridgeConfig,
        health: CommunicationHealthMonitor,
        transport: Optional[httpx.AsyncBaseTransport] = None,
    ) -> None:
        self._cfg = config
        self._health = health
        self._transport = transport

        self._loop: Optional[asyncio.AbstractEventLoop] = None
        self._stop_event: Optional[asyncio.Event] = None

        # Bounded queues created lazily inside the running asyncio event loop
        self._q_joints: Optional[asyncio.Queue[RestJointsIngestPayload]] = None
        self._q_ai: Optional[asyncio.Queue[VisionAIIngestPayload]] = None
        self._q_camera: Optional[asyncio.Queue[CameraIngestPayload]] = None
        self._q_incident: Optional[asyncio.Queue[IncidentIngestPayload]] = None

    def _build_headers(self) -> Dict[str, str]:
        headers = {'Content-Type': 'application/json'}
        if self._cfg.dashboard_api_token:
            headers['Authorization'] = f'Bearer {self._cfg.dashboard_api_token}'
        return headers

    def _put_latest_nowait(self, q: asyncio.Queue, item: Any, channel: str) -> None:
        """Drop stale item when full and insert latest value (latest-value semantics)."""
        if q.full():
            try:
                q.get_nowait()
                q.task_done()
                self._health.record_rest_drop(channel)
            except asyncio.QueueEmpty:
                pass
        try:
            q.put_nowait(item)
        except asyncio.QueueFull:
            self._health.record_rest_drop(channel)

    def enqueue_joints(self, payload: RestJointsIngestPayload) -> None:
        if self._loop is None or self._q_joints is None or self._loop.is_closed():
            return
        self._loop.call_soon_threadsafe(self._put_latest_nowait, self._q_joints, payload, 'joints')

    def enqueue_ai(self, payload: VisionAIIngestPayload) -> None:
        if self._loop is None or self._q_ai is None or self._loop.is_closed():
            return
        self._loop.call_soon_threadsafe(self._put_latest_nowait, self._q_ai, payload, 'ai')

    def enqueue_camera(self, payload: CameraIngestPayload) -> None:
        if self._loop is None or self._q_camera is None or self._loop.is_closed():
            return
        self._loop.call_soon_threadsafe(self._put_latest_nowait, self._q_camera, payload, 'camera')

    def enqueue_incident(self, payload: IncidentIngestPayload) -> None:
        if self._loop is None or self._q_incident is None or self._loop.is_closed():
            return
        self._loop.call_soon_threadsafe(self._put_latest_nowait, self._q_incident, payload, 'incident')

    def request_stop(self) -> None:
        if self._loop is not None and self._stop_event is not None and not self._loop.is_closed():
            self._loop.call_soon_threadsafe(self._stop_event.set)

    async def post_json(
        self,
        client: httpx.AsyncClient,
        channel: str,
        path: str,
        body: Dict[str, Any],
    ) -> bool:
        url = f'{self._cfg.dashboard_base_url.rstrip("/")}{path}'
        try:
            resp = await client.post(url, json=body, headers=self._build_headers())
            ok = 200 <= resp.status_code < 300
            if ok:
                self._health.record_rest_result(channel, ok=True, status_code=resp.status_code)
            else:
                snippet = resp.text[:200]
                self._health.record_rest_result(
                    channel,
                    ok=False,
                    status_code=resp.status_code,
                    error=f'HTTP {resp.status_code}: {snippet}',
                )
                logger.warning('REST POST %s failed (HTTP %d): %s', path, resp.status_code, snippet)
            return ok
        except Exception as exc:
            self._health.record_rest_result(channel, ok=False, error=f'{type(exc).__name__}: {exc}')
            logger.warning('REST POST %s network error: %s', path, exc)
            return False

    async def _worker(
        self,
        client: httpx.AsyncClient,
        q: asyncio.Queue,
        channel: str,
        path: str,
        exclude_none: bool = False,
    ) -> None:
        assert self._stop_event is not None
        while not self._stop_event.is_set():
            get_task = asyncio.create_task(q.get())
            stop_task = asyncio.create_task(self._stop_event.wait())
            done, pending = await asyncio.wait(
                {get_task, stop_task},
                return_when=asyncio.FIRST_COMPLETED,
            )
            for p in pending:
                p.cancel()
            await asyncio.gather(*pending, return_exceptions=True)

            if stop_task in done:
                break
            item = get_task.result()
            try:
                body = item.model_dump(exclude_none=exclude_none)
                await self.post_json(client, channel, path, body)
            finally:
                q.task_done()

    async def run(self) -> None:
        """Start bounded REST ingestion worker tasks until request_stop() is called."""
        self._loop = asyncio.get_running_loop()
        self._stop_event = asyncio.Event()
        self._q_joints = asyncio.Queue(maxsize=1)
        self._q_camera = asyncio.Queue(maxsize=1)
        self._q_ai = asyncio.Queue(maxsize=max(4, self._cfg.rest_queue_maxsize // 2))
        self._q_incident = asyncio.Queue(maxsize=max(8, self._cfg.rest_queue_maxsize))

        timeout = httpx.Timeout(self._cfg.rest_timeout_s)
        async with httpx.AsyncClient(timeout=timeout, transport=self._transport) as client:
            tasks = [
                asyncio.create_task(
                    self._worker(client, self._q_joints, 'joints', '/api/ingest/joints'),
                    name='rest_joints_worker',
                ),
                asyncio.create_task(
                    self._worker(client, self._q_ai, 'ai', '/api/ingest/ai'),
                    name='rest_ai_worker',
                ),
                asyncio.create_task(
                    self._worker(client, self._q_camera, 'camera', '/api/ingest/camera', exclude_none=True),
                    name='rest_camera_worker',
                ),
                asyncio.create_task(
                    self._worker(client, self._q_incident, 'incident', '/api/ingest/incident'),
                    name='rest_incident_worker',
                ),
            ]
            try:
                await asyncio.gather(*tasks)
            except asyncio.CancelledError:
                for t in tasks:
                    t.cancel()
                await asyncio.gather(*tasks, return_exceptions=True)
        logger.info('RestIngestClient stopped cleanly.')
