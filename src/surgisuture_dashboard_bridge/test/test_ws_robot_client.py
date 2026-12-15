"""Integration tests for Imad's exact `/ws/robot` protocol (`doc_mustapha_tailscale_ws.md`) & safety guards."""

import asyncio
import json
import math
import time
from typing import Any, Dict, List, Tuple

from websockets.asyncio.server import serve as ws_serve

from surgisuture_dashboard_bridge.camera_encoder import CameraFrameBuffer
from surgisuture_dashboard_bridge.config import BridgeConfig
from surgisuture_dashboard_bridge.health_monitor import CommunicationHealthMonitor
from surgisuture_dashboard_bridge.ros2_execution_adapter import ROS2ExecutionAdapter
from surgisuture_dashboard_bridge.ros2_stop_adapter import ROS2StopAdapter
from surgisuture_dashboard_bridge.schemas import (
    CameraIngestPayload,
    CameraResolution,
    IncidentIngestPayload,
    RobotAIMessage,
    RobotAIUnavailablePayload,
    RobotCameraMessage,
    RobotIncidentMessage,
    RobotJointsMessage,
    RobotJointsPayload,
)
from surgisuture_dashboard_bridge.ws_robot_client import WebSocketRobotClient


def test_ws_robot_transport_selection_never_ambiguous() -> None:
    cfg_robot = BridgeConfig.from_params_and_env(
        env={
            'DASHBOARD_BASE_URL': 'http://100.74.181.15:8000',
            'DASHBOARD_ROBOT_WS_URL': 'ws://100.74.181.15:8000/ws/robot',
            'DASHBOARD_WS_TRANSPORT': 'auto',
        }
    )
    assert cfg_robot.resolved_ws_transport() == 'robot'
    assert cfg_robot.resolved_robot_ws_url() == 'ws://100.74.181.15:8000/ws/robot'

    cfg_legacy = BridgeConfig.from_params_and_env(
        env={
            'DASHBOARD_WS_URL': 'ws://100.74.181.15:8000/ws/twin',
            'DASHBOARD_WS_TRANSPORT': 'twin',
        }
    )
    assert cfg_legacy.resolved_ws_transport() == 'twin'


def test_ws_robot_full_bidirectional_protocol_matching_imad_doc() -> None:
    async def _scenario() -> None:
        rx_by_server: List[Dict[str, Any]] = []
        server_connections = 0
        pause_called = False

        async def _handler(ws: Any) -> None:
            nonlocal server_connections
            server_connections += 1
            conn_id = server_connections

            # 1. Exact doc_mustapha_tailscale_ws.md `welcome` payload
            await ws.send(json.dumps({
                'type': 'welcome',
                'payload': {
                    'run_id': 'run-20261215-01',
                    'stitch_id': 1,
                    'nb_points': 3,
                    'pairs': [],
                    'auth': {'decision': 'pending'},
                    'stop': {'requested_at': None},
                },
            }))

            sent_cmds = False
            async for raw in ws:
                msg = json.loads(raw)
                rx_by_server.append(msg)
                mtype = msg['type']

                # Exact doc_mustapha_tailscale_ws.md flat server responses!
                if mtype == 'ping':
                    await ws.send(json.dumps({'type': 'pong', 'ts': '2026-12-15T12:35:00Z'}))
                else:
                    await ws.send(json.dumps({'type': 'ack', 'event': mtype, 'ok': True}))

                if conn_id == 1 and not sent_cmds and mtype == 'joints':
                    sent_cmds = True
                    # Exact doc_mustapha_tailscale_ws.md `execute_stitch` format (`pair`, `duration_s`)
                    await ws.send(json.dumps({
                        'type': 'execute_stitch',
                        'payload': {
                            'run_id': 'run-20261215-01',
                            'stitch_id': 1,
                            'pair': {'E': {'x': 234, 'y': 146}, 'X': {'x': 234, 'y': 178}},
                            'duration_s': 4.0,
                        },
                    }))
                    # Exact doc_mustapha_tailscale_ws.md `emergency_stop` format
                    await ws.send(json.dumps({
                        'type': 'emergency_stop',
                        'payload': {
                            'run_id': 'run-20261215-01',
                            'stitch_id': 1,
                            'reason': 'Bouton arrêt urgence Dashboard',
                            'ts': '2026-12-15T12:35:01Z',
                        },
                    }))

                if conn_id == 1 and mtype == 'stop_confirmed':
                    await ws.close(code=1012, reason='Simulated Wi-Fi roam')
                    return

        async with ws_serve(_handler, '127.0.0.1', 0) as server:
            port = server.sockets[0].getsockname()[1]
            cfg = BridgeConfig(
                dashboard_base_url=f'http://127.0.0.1:{port}',
                dashboard_robot_ws_url=f'ws://127.0.0.1:{port}/ws/robot',
                ws_transport='robot',
                ws_robot_joints_unit='rad',
                ws_app_heartbeat_s=1.0,
                telemetry_rate_hz=25.0,
                camera_rate_hz=10.0,
                ws_backoff_min_s=0.05,
                ws_backoff_max_s=0.15,
                robot_mode='physical_3dof',
                execution_mode='disabled',
                stop_strategy='hold_pose',
                stop_confirm_timeout_s=1.0,
            )
            health = CommunicationHealthMonitor(stale_timeout_s=1.0, ws_transport='robot')

            stop_ad: ROS2StopAdapter

            async def _pause_cb() -> Tuple[bool, str]:
                nonlocal pause_called
                pause_called = True
                stop_ad.update_safety_state('PAUSED', False, False, False, armed_mask=7)
                stop_ad.update_slave_motion_state('PAUSED', armed_mask=7, max_abs_vel_deg_s=0.05)
                return True, 'Paused safely (holding gravity-loaded J2/J3)'

            stop_ad = ROS2StopAdapter(cfg, health, pause_teleop_fn=_pause_cb)
            stop_ad.update_safety_state('TELEOPERATION', True, False, False, armed_mask=7)
            stop_ad.update_slave_motion_state('TELEOPERATION', armed_mask=7, max_abs_vel_deg_s=8.0)
            exec_ad = ROS2ExecutionAdapter(cfg, health, stop_ad)

            client = WebSocketRobotClient(cfg, health, stop_ad, exec_ad)
            joints_msg = RobotJointsMessage(
                type='joints',
                payload=RobotJointsPayload(
                    position=[round(math.radians(10.0), 5), round(math.radians(5.0), 5), 0.0, 0.0, 0.0, 0.0],
                    unit='rad',
                    gripper=0.0,
                ),
            )
            client.update_latest_joints(joints_msg)

            runner = asyncio.create_task(client.run())
            try:
                await asyncio.sleep(0.1)
                client.enqueue_ai(
                    RobotAIMessage(
                        type='ai',
                        payload=RobotAIUnavailablePayload(
                            obs_key='obs-spark-offline-1',
                            valid=False,
                            pairs=[],
                            reject_reasons=['spark_unavailable'],
                        ),
                    )
                )
                client.enqueue_camera(
                    RobotCameraMessage(
                        type='camera',
                        payload=CameraIngestPayload(
                            source='rgb',
                            image_ref='frame-rgb-000001',
                            calibration_id='uncalibrated',
                            calibration_state='Non calibrée',
                            fps=20.0,
                            resolution=CameraResolution(w=160, h=120),
                            rgb_data_url='data:image/jpeg;base64,/9j/4AAQ',
                        ),
                    )
                )
                client.enqueue_incident(
                    RobotIncidentMessage(
                        type='incident',
                        payload=IncidentIngestPayload(
                            type='delai_depasse',
                            gravite='critique',
                            motif='[WATCHDOG] Test watchdog',
                            action_conseillee='Inspecter USB',
                            stitch_id=None,
                        ),
                    )
                )

                deadline = time.monotonic() + 5.0
                while time.monotonic() < deadline:
                    client.update_latest_joints(joints_msg)
                    types_seen = {m['type'] for m in rx_by_server}
                    if (
                        server_connections >= 2
                        and {'joints', 'ai', 'camera', 'incident', 'ping', 'stitch_done', 'stop_confirmed'}.issubset(types_seen)
                    ):
                        break
                    await asyncio.sleep(0.03)
            finally:
                client.request_stop()
                await asyncio.wait_for(runner, timeout=3.0)

        types_seen = {m['type'] for m in rx_by_server}
        assert {'joints', 'ai', 'camera', 'incident', 'ping', 'stitch_done', 'stop_confirmed'}.issubset(types_seen)
        assert server_connections >= 2
        assert pause_called is True

        # Exact doc ping envelope: {"type": "ping", "payload": {}}
        ping_msg = next(m for m in rx_by_server if m['type'] == 'ping')
        assert ping_msg == {'type': 'ping', 'payload': {}}

        # Exact doc stitch_done fields (`status`, `stitch_id`, no fabricated mm error) + 3-DOF lockout!
        stitch_done = next(m['payload'] for m in rx_by_server if m['type'] == 'stitch_done')
        assert stitch_done['stitch_id'] == 1
        assert stitch_done['status'] == 'refuse_commissioning_3dof'
        assert stitch_done['ok'] is False
        assert 'erreur_cible_mm' not in stitch_done

        # Exact doc stop_confirmed fields: {"confirmed": true, "motif": "..."}
        stop_conf = next(m['payload'] for m in rx_by_server if m['type'] == 'stop_confirmed')
        assert stop_conf['confirmed'] is True
        assert 'Arrêt ROS 2 confirmé' in stop_conf['motif']

        # Health recorded flat `pong` RTT and flat `ack` events!
        snap = health.snapshot()
        assert snap['websocket']['welcome_count'] >= 2
        assert snap['websocket']['ack_count'] >= 3
        assert snap['websocket']['pong_count'] >= 1
        assert snap['websocket']['last_rtt_ms'] is not None

    asyncio.run(_scenario())


def test_camera_frame_buffer_enforces_same_frame_stamp_alignment() -> None:
    import numpy as np

    buf = CameraFrameBuffer(source='rgb', sync_tolerance_ns=50_000_000)
    rgb = np.full((60, 80, 3), 100, dtype=np.uint8).tobytes()
    mask = np.full((60, 80), 255, dtype=np.uint8).tobytes()

    buf.update_rgb(80, 60, 'rgb8', 80 * 3, rgb, stamp_ns=2_000_000_000)
    buf.update_mask(80, 60, 'mono8', 80, mask, stamp_ns=1_000_000_000)
    built1 = buf.build_latest_payload()
    assert built1 is not None
    assert built1[0].mask_data_url is None

    buf.update_rgb(80, 60, 'rgb8', 80 * 3, rgb, stamp_ns=3_000_000_000)
    buf.update_mask(80, 60, 'mono8', 80, mask, stamp_ns=3_000_000_000)
    built2 = buf.build_latest_payload()
    assert built2 is not None
    assert built2[0].mask_data_url is not None and built2[0].mask_data_url.startswith('data:image/png;base64,')
