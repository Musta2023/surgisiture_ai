"""Integration tests for WebSocketTwinClient (/ws/twin) and RestIngestClient (/api/ingest/*)."""

import asyncio
import json
import time
from typing import Any, Dict, List

import httpx
import pytest
from websockets.asyncio.server import serve as ws_serve

from surgisuture_dashboard_bridge.config import BridgeConfig
from surgisuture_dashboard_bridge.health_monitor import CommunicationHealthMonitor
from surgisuture_dashboard_bridge.rest_ingest_client import RestIngestClient
from surgisuture_dashboard_bridge.schemas import (
    CameraIngestPayload,
    CameraResolution,
    IncidentIngestPayload,
    RestJointsIngestPayload,
    SurgiSnapshotSummary,
    TwinPoseMessage,
    TwinPosePayload,
)
from surgisuture_dashboard_bridge.ws_twin_client import WebSocketTwinClient


def test_ws_twin_client_streams_receives_snapshot_and_reconnects() -> None:
    async def _scenario() -> None:
        received_frames: List[Dict[str, Any]] = []
        server_connections = 0
        received_snapshots: List[SurgiSnapshotSummary] = []

        async def _handler(ws: Any) -> None:
            nonlocal server_connections
            server_connections += 1
            conn_id = server_connections
            async for raw in ws:
                data = json.loads(raw)
                received_frames.append(data)
                # Reply with realistic SurgiSnapshot after update
                snap = {
                    'twin': {
                        'joints_deg': data['payload']['joints_deg'],
                        'gripper': data['payload']['gripper'],
                        'suture_progress': data['payload']['suture_progress'],
                    },
                    'auth': {'decision': 'waiting'},
                    'stop': {'requested_at': None},
                    'execution': {'stitch_id': 1},
                }
                await ws.send(json.dumps(snap))
                # Force a disconnect on first connection after 3 frames to verify reconnect!
                if conn_id == 1 and len(received_frames) >= 3:
                    await ws.close(code=1012, reason='Simulated Wi-Fi roam')
                    return

        async with ws_serve(_handler, '127.0.0.1', 0) as server:
            port = server.sockets[0].getsockname()[1]
            cfg = BridgeConfig(
                dashboard_base_url=f'http://127.0.0.1:{port}',
                dashboard_ws_url=f'ws://127.0.0.1:{port}/ws/twin',
                telemetry_rate_hz=40.0,
                telemetry_stale_timeout_s=1.0,
                ws_backoff_min_s=0.05,
                ws_backoff_max_s=0.2,
                ws_ping_interval_s=5.0,
            )
            health = CommunicationHealthMonitor(stale_timeout_s=1.0)
            client = WebSocketTwinClient(
                config=cfg,
                health=health,
                on_snapshot=lambda summary, _raw: received_snapshots.append(summary),
            )

            pose = TwinPoseMessage(
                type='twin_pose',
                payload=TwinPosePayload(
                    joints_deg=[-12.4, 28.5, 64.2, 0.0, 0.0, 0.0],
                    gripper=0.0,
                    suture_progress=0.0,
                ),
            )
            client.update_latest_pose(pose)

            runner = asyncio.create_task(client.run())
            try:
                deadline = time.monotonic() + 4.0
                while time.monotonic() < deadline:
                    client.update_latest_pose(pose)
                    if server_connections >= 2 and len(received_frames) >= 6 and len(received_snapshots) >= 4:
                        break
                    await asyncio.sleep(0.03)
            finally:
                client.request_stop()
                await asyncio.wait_for(runner, timeout=3.0)

        assert server_connections >= 2, 'Expected automatic WS reconnection after drop'
        assert len(received_frames) >= 6
        assert received_frames[0]['type'] == 'twin_pose'
        assert received_frames[0]['payload']['joints_deg'] == [-12.4, 28.5, 64.2, 0.0, 0.0, 0.0]
        assert len(received_snapshots) >= 4
        assert received_snapshots[-1].execution_stitch_id == 1

    asyncio.run(_scenario())


def test_ws_twin_client_pauses_tx_when_telemetry_is_stale() -> None:
    async def _scenario() -> None:
        received_frames: List[Dict[str, Any]] = []

        async def _handler(ws: Any) -> None:
            async for raw in ws:
                received_frames.append(json.loads(raw))

        async with ws_serve(_handler, '127.0.0.1', 0) as server:
            port = server.sockets[0].getsockname()[1]
            cfg = BridgeConfig(
                dashboard_base_url=f'http://127.0.0.1:{port}',
                dashboard_ws_url=f'ws://127.0.0.1:{port}/ws/twin',
                telemetry_rate_hz=25.0,
                telemetry_stale_timeout_s=0.15,
            )
            health = CommunicationHealthMonitor(stale_timeout_s=0.15)
            client = WebSocketTwinClient(config=cfg, health=health)

            # Inject an ALREADY STALE pose from 5 seconds ago
            stale_pose = TwinPoseMessage(
                type='twin_pose',
                payload=TwinPosePayload(joints_deg=[1.0, 2.0, 3.0, 0.0, 0.0, 0.0], gripper=0.0, suture_progress=0.0),
            )
            client.update_latest_pose(stale_pose, received_mono=time.monotonic() - 5.0)

            runner = asyncio.create_task(client.run())
            try:
                await asyncio.sleep(0.35)
            finally:
                client.request_stop()
                await asyncio.wait_for(runner, timeout=3.0)

        assert len(received_frames) == 0, 'Stale physical feedback must NOT be transmitted'

    asyncio.run(_scenario())


def test_rest_ingest_client_dispatches_all_endpoints_with_auth() -> None:
    async def _scenario() -> None:
        captured: List[Dict[str, Any]] = []

        def _mock_handler(request: httpx.Request) -> httpx.Response:
            captured.append({
                'path': request.url.path,
                'auth': request.headers.get('authorization'),
                'body': json.loads(request.content.decode('utf-8')),
            })
            return httpx.Response(200, json={'ok': True})

        cfg = BridgeConfig(
            dashboard_base_url='http://surgisuture-dashboard:8000',
            dashboard_ws_url='ws://surgisuture-dashboard:8000/ws/twin',
            dashboard_api_token='secret-dash-token',
        )
        health = CommunicationHealthMonitor()
        client = RestIngestClient(cfg, health, transport=httpx.MockTransport(_mock_handler))
        task = asyncio.create_task(client.run())
        try:
            await asyncio.sleep(0.05)
            client.enqueue_joints(
                RestJointsIngestPayload(
                    position=[1.0, 2.0, 3.0, 0.0, 0.0, 0.0],
                    unit='deg',
                    gripper=0.0,
                    suture_progress=0.0,
                    arm_state_label='Commissioning 3-DOF — Désarmé',
                )
            )
            client.enqueue_incident(
                IncidentIngestPayload(
                    type='delai_depasse',
                    gravite='critique',
                    motif='[WATCHDOG] Timeout ESP32 Slave',
                    action_conseillee='Vérifier USB',
                    stitch_id=None,
                )
            )
            client.enqueue_camera(
                CameraIngestPayload(
                    source='rgb',
                    image_ref='frame-rgb-000001',
                    calibration_id='uncalibrated',
                    calibration_state='Non calibrée',
                    fps=15.0,
                    resolution=CameraResolution(w=320, h=240),
                    rgb_data_url='data:image/jpeg;base64,/9j/4AAQ',
                )
            )

            deadline = time.monotonic() + 2.0
            while len(captured) < 3 and time.monotonic() < deadline:
                await asyncio.sleep(0.02)
        finally:
            client.request_stop()
            await asyncio.wait_for(task, timeout=2.0)

        paths = {c['path'] for c in captured}
        assert paths == {'/api/ingest/joints', '/api/ingest/incident', '/api/ingest/camera'}
        for item in captured:
            assert item['auth'] == 'Bearer secret-dash-token'
        cam_item = next(c for c in captured if c['path'] == '/api/ingest/camera')
        assert cam_item['body']['source'] == 'rgb'
        assert 'edges_data_url' not in cam_item['body']  # exclude_none=True avoids sending null when absent

    asyncio.run(_scenario())
