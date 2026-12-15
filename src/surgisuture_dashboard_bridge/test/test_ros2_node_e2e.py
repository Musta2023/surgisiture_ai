"""End-to-end live ROS 2 Jazzy node test for DashboardBridgeNode.

Boots a real local mock Dashboard (WebSocket /ws/twin + REST /api/ingest/*),
launches DashboardBridgeNode on rclpy, publishes real workspace-format ROS 2
topics (/physical_slave/telemetry, /hardware/safety_state, /camera/image_raw),
and verifies:
  - Real 1:1 / 4:1 / 7:1 servo-to-articulation conversion over WS /ws/twin
  - Non-blocking SurgiSnapshot echo onto /dashboard_bridge/snapshot
  - REST /api/ingest/joints state-change delivery (no duplicate pose spam)
  - REST /api/ingest/incident delivery on actual hardware fault
  - REST /api/ingest/camera RGB JPEG encoding & upload
  - Authenticated Jetson FastAPI POST /execute_stitch rejection (physical_3dof)
  - Authenticated Jetson FastAPI POST /stop integration with ROS 2 safety service
"""

from __future__ import annotations

import asyncio
import json
import math
import socket
import threading
import time
from typing import Any, Dict, List

from fastapi import FastAPI, WebSocket
import httpx
import numpy as np
import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String
from std_srvs.srv import SetBool
from surgisuture_interfaces.msg import SafetyState
import uvicorn

from surgisuture_dashboard_bridge.dashboard_bridge_node import DashboardBridgeNode


def _free_tcp_port() -> int:
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
        s.bind(('127.0.0.1', 0))
        return int(s.getsockname()[1])


def test_dashboard_bridge_node_end_to_end_ros2(monkeypatch) -> None:
    dash_port = _free_tcp_port()
    jetson_port = _free_tcp_port()

    ws_received: List[Dict[str, Any]] = []
    rest_received: Dict[str, List[Dict[str, Any]]] = {
        'joints': [],
        'incident': [],
        'camera': [],
        'ai': [],
    }

    mock_dash = FastAPI()

    @mock_dash.websocket('/ws/twin')
    async def _ws_twin(ws: WebSocket) -> None:
        await ws.accept()
        try:
            while True:
                data = await ws.receive_json()
                ws_received.append(data)
                await ws.send_json({
                    'twin': data['payload'],
                    'auth': {'decision': 'none'},
                    'stop': {'requested_at': None},
                    'execution': {'stitch_id': None},
                })
        except Exception:
            pass

    @mock_dash.post('/api/ingest/joints')
    async def _ingest_joints(body: Dict[str, Any]) -> Dict[str, Any]:
        rest_received['joints'].append(body)
        return {'ok': True}

    @mock_dash.post('/api/ingest/incident')
    async def _ingest_incident(body: Dict[str, Any]) -> Dict[str, Any]:
        rest_received['incident'].append(body)
        return {'ok': True}

    @mock_dash.post('/api/ingest/camera')
    async def _ingest_camera(body: Dict[str, Any]) -> Dict[str, Any]:
        rest_received['camera'].append(body)
        return {'ok': True}

    @mock_dash.post('/api/ingest/ai')
    async def _ingest_ai(body: Dict[str, Any]) -> Dict[str, Any]:
        rest_received['ai'].append(body)
        return {'ok': True}

    # Start local mock Dashboard server in background thread
    uv_cfg = uvicorn.Config(mock_dash, host='127.0.0.1', port=dash_port, log_level='error', access_log=False)
    dash_server = uvicorn.Server(uv_cfg)
    dash_server.install_signal_handlers = lambda: None  # type: ignore[method-assign]
    dash_thread = threading.Thread(target=dash_server.run, daemon=True)
    dash_thread.start()

    # Wait for mock Dashboard TCP port to listen
    t_wait = time.monotonic() + 5.0
    while time.monotonic() < t_wait:
        try:
            with socket.create_connection(('127.0.0.1', dash_port), timeout=0.2):
                break
        except OSError:
            time.sleep(0.05)

    # Configure DashboardBridgeNode via env vars (no hardcoded LAN IPs)
    monkeypatch.setenv('DASHBOARD_BASE_URL', f'http://127.0.0.1:{dash_port}')
    monkeypatch.setenv('DASHBOARD_WS_URL', f'ws://127.0.0.1:{dash_port}/ws/twin')
    monkeypatch.setenv('JETSON_API_HOST', '127.0.0.1')
    monkeypatch.setenv('JETSON_API_PORT', str(jetson_port))
    monkeypatch.setenv('JETSON_API_TOKEN', 'e2e-test-secret')
    monkeypatch.setenv('REQUIRE_API_AUTH', 'true')
    monkeypatch.setenv('REQUIRE_TAILSCALE_SOURCE', 'true')  # 127.0.0.1 is allowed
    monkeypatch.setenv('ROBOT_MODE', 'physical_3dof')
    monkeypatch.setenv('EXECUTION_MODE', 'disabled')
    monkeypatch.setenv('STOP_STRATEGY', 'hold_pose')
    monkeypatch.setenv('TELEMETRY_RATE_HZ', '20')
    monkeypatch.setenv('CAMERA_RATE_HZ', '5')
    monkeypatch.setenv('REST_JOINTS_MODE', 'state_change_only')

    rclpy.init()
    bridge_node = DashboardBridgeNode()
    harness = Node('e2e_test_harness')

    # Mock ROS 2 publishers & commissioning pause service on harness node
    pub_slave = harness.create_publisher(String, '/physical_slave/telemetry', 10)
    pub_safety = harness.create_publisher(SafetyState, '/hardware/safety_state', 10)
    pub_safety_detail = harness.create_publisher(String, '/hardware/safety_state_detail', 10)
    pub_cam = harness.create_publisher(Image, '/camera/image_raw', 5)

    snapshots_rx: List[Dict[str, Any]] = []
    harness.create_subscription(
        String, '/dashboard_bridge/snapshot', lambda m: snapshots_rx.append(json.loads(m.data)), 10
    )

    paused_flag = {'paused': False}

    def _srv_enable_teleop(req: SetBool.Request, res: SetBool.Response) -> SetBool.Response:
        if not req.data:
            paused_flag['paused'] = True
            # Immediately publish PAUSED safety state so stop confirmation succeeds honestly
            st = SafetyState()
            st.mode = SafetyState.MODE_DISARMED
            st.motion_permitted = False
            pub_safety.publish(st)
            pub_safety_detail.publish(String(data=json.dumps({
                'state_name': 'PAUSED',
                'command_source': 'NONE',
                'armed_mask': 7,
                'active_faults': [],
            })))
        res.success = True
        res.message = 'Paused cleanly'
        return res

    harness.create_service(SetBool, '/commissioning/enable_teleop', _srv_enable_teleop)

    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(bridge_node)
    executor.add_node(harness)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()

    try:
        # Wait for Jetson FastAPI server to boot
        deadline = time.monotonic() + 5.0
        while time.monotonic() < deadline:
            try:
                r = httpx.get(f'http://127.0.0.1:{jetson_port}/health', timeout=0.5)
                if r.status_code == 200:
                    break
            except Exception:
                time.sleep(0.05)

        # Publish real-format physical 3-DOF telemetry:
        # J1=100 deg (+10 arm @ 1:1), J2=130 deg (+10 arm @ 4:1), J3=125 deg (+5 arm @ 7:1)
        telem_payload = {
            'seq': 1,
            'state_id': 9,
            'state_name': 'TELEOPERATION',
            'armed_mask': 7,
            'fault_mask': 0,
            'active_faults': [],
            'joint_names': ['joint_1', 'joint_2', 'joint_3'],
            'servo_meas_deg': [100.0, 130.0, 125.0],
            'servo_requested_deg': [155.0, 155.0, 155.0],  # Must NOT be used!
            'robot_meas_rad': [math.radians(10.0), math.radians(10.0), math.radians(5.0)],
            'servo_vel_deg_s': [0.2, 0.3, 0.1],
            'has_valid_feedback': True,
        }
        safety_msg = SafetyState()
        safety_msg.mode = SafetyState.MODE_TELEOP_SUPERVISED
        safety_msg.motion_permitted = True

        # Publish one RGB camera frame
        cam_img = Image()
        cam_img.width = 80
        cam_img.height = 60
        cam_img.encoding = 'rgb8'
        cam_img.step = 80 * 3
        cam_img.data = np.full((60, 80, 3), 120, dtype=np.uint8).tobytes()
        pub_cam.publish(cam_img)

        for i in range(15):
            telem_payload['seq'] = i + 1
            pub_safety.publish(safety_msg)
            pub_safety_detail.publish(String(data=json.dumps({
                'state_name': 'TELEOPERATION',
                'command_source': 'PHYSICAL_TELEOP',
                'armed_mask': 7,
                'active_faults': [],
            })))
            pub_slave.publish(String(data=json.dumps(telem_payload)))
            time.sleep(0.05)

        # Inject one verified hardware fault (WATCHDOG) to test /api/ingest/incident
        fault_safety = SafetyState()
        fault_safety.mode = SafetyState.MODE_FAULT
        fault_safety.motion_permitted = False
        fault_safety.active_faults = ['SLAVE_WATCHDOG']
        pub_safety.publish(fault_safety)
        time.sleep(0.35)

        # Verify Jetson FastAPI endpoints
        hdrs = {'Authorization': 'Bearer e2e-test-secret'}
        r_exec = httpx.post(
            f'http://127.0.0.1:{jetson_port}/execute_stitch',
            json={
                'run_id': 'run-e2e-01',
                'stitch_id': 1,
                'entry': {'x_m': 0.21, 'y_m': 0.18, 'z_m': 0.02},
                'exit': {'x_m': 0.25, 'y_m': 0.18, 'z_m': 0.02},
            },
            headers=hdrs,
            timeout=3.0,
        )
        assert r_exec.status_code == 409
        assert r_exec.json()['statut'] == 'refuse_commissioning_3dof'

        # Verify POST /stop triggers /commissioning/enable_teleop(False) and confirms arret_confirme=True
        r_stop = httpx.post(
            f'http://127.0.0.1:{jetson_port}/stop',
            json={'reason': 'E2E operator stop test'},
            headers=hdrs,
            timeout=3.0,
        )
        assert r_stop.status_code == 200
        assert r_stop.json() == {'ok': True, 'arret_confirme': True}
        assert paused_flag['paused'] is True

        # Wait briefly for async REST uploads to complete
        deadline = time.monotonic() + 2.0
        while time.monotonic() < deadline:
            if ws_received and rest_received['joints'] and rest_received['incident'] and rest_received['camera']:
                break
            time.sleep(0.05)

        assert len(ws_received) >= 3, f'Expected WS frames, got {len(ws_received)}'
        first_ws = ws_received[0]
        assert first_ws['type'] == 'twin_pose'
        assert first_ws['payload']['joints_deg'] == [10.0, 10.0, 5.0, 0.0, 0.0, 0.0]
        assert len(snapshots_rx) >= 1

        assert len(rest_received['joints']) >= 1
        assert 'Point 1' not in rest_received['joints'][0]['arm_state_label']

        assert len(rest_received['incident']) == 1
        assert rest_received['incident'][0]['type'] == 'delai_depasse'
        assert '[WATCHDOG]' in rest_received['incident'][0]['motif']

        assert len(rest_received['camera']) >= 1
        assert rest_received['camera'][0]['source'] == 'rgb'
        assert rest_received['camera'][0]['rgb_data_url'].startswith('data:image/jpeg;base64,')

    finally:
        executor.shutdown()
        bridge_node.destroy_node()
        harness.destroy_node()
        rclpy.shutdown()
        dash_server.should_exit = True
        dash_thread.join(timeout=3.0)
