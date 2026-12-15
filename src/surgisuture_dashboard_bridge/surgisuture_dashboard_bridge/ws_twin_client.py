"""Persistent asynchronous WebSocket Digital Twin telemetry client (/ws/twin).

Transmits validated `twin_pose` JSON frames at a configurable rate (default 20 Hz)
while concurrently receiving Dashboard `SurgiSnapshot` updates without blocking TX.

Resilience guarantees:
  - Bounded exponential backoff with jitter on network disconnects or Wi-Fi roaming.
  - Protocol-level ping/pong keepalive + connection timeout.
  - Latest-value pose slot (no unbounded queue growth or stale backlog).
  - Data freshness enforcement: pauses pose TX if physical feedback becomes stale.
  - Strictly read-only with respect to robot actuation (never triggers motion from snapshots).
"""

from __future__ import annotations

import asyncio
import json
import logging
import random
import threading
import time
from typing import Any, Callable, Dict, Optional

from websockets.asyncio.client import connect as ws_connect
from websockets.exceptions import ConnectionClosed

from surgisuture_dashboard_bridge.config import BridgeConfig
from surgisuture_dashboard_bridge.health_monitor import CommunicationHealthMonitor
from surgisuture_dashboard_bridge.schemas import SurgiSnapshotSummary, TwinPoseMessage

logger = logging.getLogger(__name__)


class WebSocketTwinClient:
    """Async WebSocket client pushing latest TwinPoseMessage to /ws/twin."""

    def __init__(
        self,
        config: BridgeConfig,
        health: CommunicationHealthMonitor,
        on_snapshot: Optional[Callable[[SurgiSnapshotSummary, Dict[str, Any]], None]] = None,
    ) -> None:
        self._cfg = config
        self._health = health
        self._on_snapshot = on_snapshot

        self._pose_lock = threading.Lock()
        self._latest_pose: Optional[TwinPoseMessage] = None
        self._latest_pose_mono: float = 0.0
        self._latest_pose_seq: int = 0
        self._last_sent_seq: int = -1

        self._latest_snapshot_lock = threading.Lock()
        self._latest_snapshot: Optional[SurgiSnapshotSummary] = None

        self._stop_event = asyncio.Event()
        self._running = False

    def update_latest_pose(self, message: TwinPoseMessage, received_mono: Optional[float] = None) -> None:
        """Thread-safe O(1) latest-value update called from ROS 2 telemetry callbacks."""
        now = time.monotonic() if received_mono is None else float(received_mono)
        with self._pose_lock:
            self._latest_pose = message
            self._latest_pose_mono = now
            self._latest_pose_seq += 1

    def get_latest_snapshot(self) -> Optional[SurgiSnapshotSummary]:
        with self._latest_snapshot_lock:
            return self._latest_snapshot

    def _get_fresh_pose(self) -> Optional[TwinPoseMessage]:
        now = time.monotonic()
        with self._pose_lock:
            if self._latest_pose is None:
                return None
            age = now - self._latest_pose_mono
            if age > self._cfg.telemetry_stale_timeout_s:
                return None
            return self._latest_pose

    def request_stop(self) -> None:
        self._stop_event.set()

    async def run(self) -> None:
        """Main reconnection supervisor loop. Runs until request_stop() is called."""
        self._stop_event.clear()
        self._running = True
        backoff = self._cfg.ws_backoff_min_s

        headers: Dict[str, str] = {}
        if self._cfg.dashboard_api_token:
            headers['Authorization'] = f'Bearer {self._cfg.dashboard_api_token}'

        logger.info(
            'WebSocketTwinClient starting -> %s (target_rate=%.1f Hz)',
            self._cfg.dashboard_ws_url,
            self._cfg.telemetry_rate_hz,
        )

        while not self._stop_event.is_set():
            try:
                async with ws_connect(
                    self._cfg.dashboard_ws_url,
                    additional_headers=headers or None,
                    open_timeout=self._cfg.ws_connect_timeout_s,
                    ping_interval=self._cfg.ws_ping_interval_s,
                    ping_timeout=self._cfg.ws_ping_timeout_s,
                    close_timeout=2.0,
                    max_size=2 * 1024 * 1024,
                    max_queue=16,
                ) as ws:
                    self._health.record_ws_connected()
                    backoff = self._cfg.ws_backoff_min_s
                    logger.info('Connected to Dashboard Digital Twin WS: %s', self._cfg.dashboard_ws_url)

                    tx_task = asyncio.create_task(self._tx_loop(ws), name='ws_twin_tx')
                    rx_task = asyncio.create_task(self._rx_loop(ws), name='ws_twin_rx')
                    stop_task = asyncio.create_task(self._stop_event.wait(), name='ws_twin_stop')

                    done, pending = await asyncio.wait(
                        {tx_task, rx_task, stop_task},
                        return_when=asyncio.FIRST_COMPLETED,
                    )
                    for task in pending:
                        task.cancel()
                    await asyncio.gather(*pending, return_exceptions=True)

                    # Re-raise unexpected transport exceptions from completed tasks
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
                    'Dashboard WS disconnected (%s); reconnecting in %.2f s',
                    err_text,
                    sleep_s,
                )
                try:
                    await asyncio.wait_for(self._stop_event.wait(), timeout=sleep_s)
                except asyncio.TimeoutError:
                    pass
                backoff = min(self._cfg.ws_backoff_max_s, backoff * 2.0)

        self._health.record_ws_disconnected('stopped')
        self._running = False
        logger.info('WebSocketTwinClient stopped cleanly.')

    async def _tx_loop(self, ws: Any) -> None:
        period_s = 1.0 / max(1.0, float(self._cfg.telemetry_rate_hz))
        next_tick = time.monotonic()

        while not self._stop_event.is_set():
            now = time.monotonic()
            if now < next_tick:
                await asyncio.sleep(next_tick - now)
            next_tick = max(time.monotonic(), next_tick + period_s)

            pose = self._get_fresh_pose()
            if pose is None:
                continue

            payload_str = pose.model_dump_json()
            try:
                t0 = time.monotonic()
                await asyncio.wait_for(ws.send(payload_str), timeout=self._cfg.ws_connect_timeout_s)
                _ = t0
                self._health.record_ws_tx(ok=True)
            except ConnectionClosed:
                raise
            except Exception as exc:
                self._health.record_ws_tx(ok=False, error=str(exc))
                raise

    async def _rx_loop(self, ws: Any) -> None:
        async for raw_msg in ws:
            if self._stop_event.is_set():
                break
            if isinstance(raw_msg, bytes):
                try:
                    raw_msg = raw_msg.decode('utf-8', errors='replace')
                except Exception:
                    continue
            try:
                parsed = json.loads(raw_msg)
            except json.JSONDecodeError:
                logger.debug('Ignoring non-JSON inbound WS message from Dashboard')
                continue

            if not isinstance(parsed, dict):
                continue

            summary = SurgiSnapshotSummary.from_raw_snapshot(parsed)
            with self._latest_snapshot_lock:
                self._latest_snapshot = summary
            self._health.record_ws_rx_snapshot()

            if self._on_snapshot is not None:
                try:
                    self._on_snapshot(summary, parsed)
                except Exception as exc:
                    logger.warning('Snapshot observer callback error: %s', exc)
