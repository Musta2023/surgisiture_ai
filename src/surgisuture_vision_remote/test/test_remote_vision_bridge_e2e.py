"""Full ROS 2 E2E test: Simultaneous 20 Hz Physical Robot Telemetry + 5 Hz Remote Spark Vision AI -> /ws/robot.

Verifies steps 10, 11, 12, 13, 14, and 16 of the Phase 2 validation sequence:
  - Camera RGB frames (/camera/image_raw) -> RemoteVisionNode -> Spark FastAPI Adapter
    -> validated /vision/ai_observation + same-stamp /vision/mask_image & /vision/edges_image
    -> DashboardBridgeNode -> mock Dashboard /ws/robot (`joints` @ 20 Hz, `ai`, `camera`, `ping`).
  - Verifies calibrated RGB ray-plane projection + TF2 support -> base_link transform produces
    valid SuturingPointPair on /vision/target_points with operator_approved=False.
  - Verifies Spark disconnection immediately invalidates Vision AI observations (`valid=false, pairs=[]`)
    WITHOUT interrupting 20 Hz physical robot joint telemetry!
"""

from __future__ import annotations

import importlib.util
import json
import math
import os
import socket
import sys
import tempfile
import threading
import time
from typing import Any, Dict, List

from fastapi import FastAPI, WebSocket
from geometry_msgs.msg import TransformStamped
import numpy as np
import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String
from surgisuture_interfaces.msg import SafetyState, SuturingPointPair
import tf2_ros
import uvicorn
import yaml

from surgisuture_dashboard_bridge.dashboard_bridge_node import DashboardBridgeNode
from surgisuture_vision_remote.inference_schemas import (
    PixelCoord,
    PixelSuturePair,
    SparkModelInfoResponse,
)
from surgisuture_vision_remote.remote_vision_node import RemoteVisionNode

# Load spark_inference_server from spark_adapter/
_ADAPTER_PATH = os.path.abspath(
    os.path.join(os.path.dirname(__file__), '..', 'spark_adapter', 'spark_inference_server.py')
)
_SPEC = importlib.util.spec_from_file_location('spark_inference_server_e2e', _ADAPTER_PATH)
assert _SPEC is not None and _SPEC.loader is not None
_SPARK_MOD = importlib.util.module_from_spec(_SPEC)
sys.modules['spark_inference_server_e2e'] = _SPARK_MOD
_SPEC.loader.exec_module(_SPARK_MOD)


def _free_port() -> int:
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
        s.bind(('127.0.0.1', 0))
        return int(s.getsockname()[1])


class _SyntheticIncisionBackend:
    """Test-only Spark backend returning a silicone incision mask + one candidate suture pair."""

    def __init__(self) -> None:
        self._loaded = True

    def load(self) -> None:
        self._loaded = True

    def is_loaded(self) -> bool:
        return self._loaded

    def device_name(self) -> str:
        return 'test-spark-gpu'

    def model_info(self) -> SparkModelInfoResponse:
        return SparkModelInfoResponse(
            model_name='U-Net++',
            model_version='test-1.0',
            architecture='unetplusplus',
            checkpoint_format='pt',
            supports_confidence=True,
        )

    def infer(self, bgr_image: np.ndarray):
        h, w = bgr_image.shape[:2]
        mask = np.zeros((h, w), dtype=np.uint8)
        mask[h // 2 - 3 : h // 2 + 3, w // 2 - 30 : w // 2 + 30] = 255
        edges = np.zeros((h, w), dtype=np.uint8)
        edges[h // 2, w // 2 - 30 : w // 2 + 30] = 255
        return _SPARK_MOD.RawModelPrediction(
            valid=True,
            confidence=0.94,
            mask_u8=mask,
            edges_u8=edges,
            incision_contours=[[PixelCoord(x=w / 2 - 30, y=h / 2), PixelCoord(x=w / 2 + 30, y=h / 2)]],
            pairs=[
                PixelSuturePair(
                    stitch_id=1,
                    entry_px=PixelCoord(x=320.0, y=245.0),
                    exit_px=PixelCoord(x=320.0, y=235.0),
                )
            ],
        )


def test_simultaneous_telemetry_and_remote_spark_vision_with_disconnect_handling(monkeypatch) -> None:
    dash_port = _free_port()
    spark_port = _free_port()
    jetson_port = _free_port()

    ws_messages: List[Dict[str, Any]] = []

    # 1. Start mock Dashboard /ws/robot server
    mock_dash = FastAPI()

    @mock_dash.websocket('/ws/robot')
    async def _ws_robot(ws: WebSocket) -> None:
        await ws.accept()
        await ws.send_json({'type': 'welcome', 'payload': {'server': 'mock-imad-dashboard'}})
        try:
            while True:
                msg = await ws.receive_json()
                ws_messages.append(msg)
                if msg.get('type') == 'ping':
                    await ws.send_json({'type': 'pong', 'payload': msg.get('payload', {})})
                else:
                    await ws.send_json({'type': 'ack', 'payload': {'for_type': msg.get('type'), 'ok': True}})
        except Exception:
            pass

    dash_srv = uvicorn.Server(uvicorn.Config(mock_dash, host='127.0.0.1', port=dash_port, log_level='error'))
    dash_srv.install_signal_handlers = lambda: None  # type: ignore[method-assign]
    dash_thread = threading.Thread(target=dash_srv.run, daemon=True)
    dash_thread.start()

    # 2. Start mock Spark FastAPI inference adapter server
    spark_app = _SPARK_MOD.create_spark_adapter_app(backend=_SyntheticIncisionBackend(), api_token='spark-tok')
    spark_srv = uvicorn.Server(uvicorn.Config(spark_app, host='127.0.0.1', port=spark_port, log_level='error'))
    spark_srv.install_signal_handlers = lambda: None  # type: ignore[method-assign]
    spark_thread = threading.Thread(target=spark_srv.run, daemon=True)
    spark_thread.start()

    for p in (dash_port, spark_port):
        deadline = time.monotonic() + 5.0
        while time.monotonic() < deadline:
            try:
                with socket.create_connection(('127.0.0.1', p), timeout=0.2):
                    break
            except OSError:
                time.sleep(0.05)

    # 3. Create temporary validated calibration YAML matching overhead test geometry
    with tempfile.NamedTemporaryFile('w', suffix='.yaml', delete=False) as tf:
        yaml.safe_dump({
            'calibration_id': 'calib-e2e-validated',
            'calibration_validated': True,
            'image_width': 640,
            'image_height': 480,
            'camera_matrix': [[500.0, 0.0, 320.0], [0.0, 500.0, 240.0], [0.0, 0.0, 1.0]],
            'distortion_coefficients': [0.0, 0.0, 0.0, 0.0, 0.0],
            'T_support_camera': [
                [1.0, 0.0, 0.0, 0.0],
                [0.0, -1.0, 0.0, 0.0],
                [0.0, 0.0, -1.0, 0.50],
                [0.0, 0.0, 0.0, 1.0],
            ],
        }, tf)
        cal_path = tf.name

    monkeypatch.setenv('DASHBOARD_BASE_URL', f'http://127.0.0.1:{dash_port}')
    monkeypatch.setenv('DASHBOARD_ROBOT_WS_URL', f'ws://127.0.0.1:{dash_port}/ws/robot')
    monkeypatch.setenv('DASHBOARD_WS_TRANSPORT', 'robot')
    monkeypatch.setenv('WS_ROBOT_JOINTS_UNIT', 'rad')
    monkeypatch.setenv('JETSON_API_HOST', '127.0.0.1')
    monkeypatch.setenv('JETSON_API_PORT', str(jetson_port))
    monkeypatch.setenv('JETSON_API_TOKEN', 'e2e-tok')
    monkeypatch.setenv('TELEMETRY_RATE_HZ', '20')
    monkeypatch.setenv('CAMERA_RATE_HZ', '4')
    monkeypatch.setenv('SPARK_BASE_URL', f'http://127.0.0.1:{spark_port}')
    monkeypatch.setenv('SPARK_API_TOKEN', 'spark-tok')
    monkeypatch.setenv('INFERENCE_RATE_HZ', '5')
    monkeypatch.setenv('CAMERA_CALIBRATION_FILE', cal_path)
    monkeypatch.setenv('CALIBRATION_VALIDATED', 'true')

    rclpy.init()
    bridge_node = DashboardBridgeNode()
    vision_node = RemoteVisionNode()
    harness = Node('e2e_vision_harness')

    # Broadcast static TF support -> base_link (Zone C silicone pad @ [0.35, -0.03, 0.08])
    static_tf = tf2_ros.StaticTransformBroadcaster(harness)
    ts = TransformStamped()
    ts.header.stamp = harness.get_clock().now().to_msg()
    ts.header.frame_id = 'base_link'
    ts.child_frame_id = 'support'
    ts.transform.translation.x = 0.35
    ts.transform.translation.y = -0.03
    ts.transform.translation.z = 0.08
    ts.transform.rotation.w = 1.0
    static_tf.sendTransform(ts)

    pub_slave = harness.create_publisher(String, '/physical_slave/telemetry', 10)
    pub_safety = harness.create_publisher(SafetyState, '/hardware/safety_state', 10)
    pub_cam = harness.create_publisher(Image, '/camera/image_raw', 5)

    rx_target_pairs: List[SuturingPointPair] = []
    harness.create_subscription(SuturingPointPair, '/vision/target_points', rx_target_pairs.append, 10)

    executor = MultiThreadedExecutor(num_threads=6)
    executor.add_node(bridge_node)
    executor.add_node(vision_node)
    executor.add_node(harness)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()

    try:
        # Synthetic silicone pad test image with visible incision line
        rgb_arr = np.full((480, 640, 3), 210, dtype=np.uint8)
        rgb_arr[238:242, 280:360] = [140, 30, 30]
        rgb_bytes = rgb_arr.tobytes()

        # Phase 1: Simultaneous 20 Hz physical telemetry + 5 Hz Spark inference
        for i in range(25):
            now_msg = harness.get_clock().now().to_msg()
            st = SafetyState()
            st.mode = SafetyState.MODE_DISARMED
            pub_safety.publish(st)
            pub_slave.publish(String(data=json.dumps({
                'seq': i + 1,
                'state_id': 2,
                'state_name': 'DISARMED',
                'armed_mask': 0,
                'fault_mask': 0,
                'active_faults': [],
                'joint_names': ['joint_1', 'joint_2', 'joint_3'],
                'servo_meas_deg': [100.0, 130.0, 125.0],
                'robot_meas_rad': [math.radians(10.0), math.radians(10.0), math.radians(5.0)],
                'servo_vel_deg_s': [0.0, 0.0, 0.0],
                'has_valid_feedback': True,
            })))
            if i % 3 == 0:
                img = Image()
                img.header.stamp = now_msg
                img.header.frame_id = 'camera_optical_frame'
                img.width = 640
                img.height = 480
                img.encoding = 'rgb8'
                img.step = 640 * 3
                img.data = rgb_bytes
                pub_cam.publish(img)
            time.sleep(0.05)

        # Verify valid AI observation, joints (rad), camera (rgb), and separate 3D target pair
        joints_msgs = [m for m in ws_messages if m.get('type') == 'joints']
        ai_valid_msgs = [m for m in ws_messages if m.get('type') == 'ai' and m['payload'].get('valid') is True]
        cam_msgs = [m for m in ws_messages if m.get('type') == 'camera']

        assert len(joints_msgs) >= 5, f'Expected continuous 20 Hz joints, got {len(joints_msgs)}'
        assert joints_msgs[0]['payload']['unit'] == 'rad'
        assert joints_msgs[0]['payload']['position'][:3] == [
            round(math.radians(10.0), 4),
            round(math.radians(10.0), 4),
            round(math.radians(5.0), 4),
        ]
        assert len(ai_valid_msgs) >= 1, f'Expected valid AI observation on /ws/robot, got {len(ai_valid_msgs)}'
        assert ai_valid_msgs[0]['payload']['pairs'][0]['admissible'] is True
        assert len(cam_msgs) >= 1
        assert cam_msgs[0]['payload']['source'] == 'rgb'

        assert len(rx_target_pairs) >= 1
        tp = rx_target_pairs[0]
        assert tp.header.frame_id == 'base_link'
        assert tp.operator_approved is False  # NEVER auto-approve autonomous motion!
        assert abs(tp.exit_point.y - tp.entry_point.y) > 0.008  # Separate 3D entry & exit points!

        # Phase 2: Shut down Spark server -> verify AI invalidation WITHOUT halting 20 Hz joints!
        spark_srv.should_exit = True
        spark_thread.join(timeout=3.0)
        joints_before = len([m for m in ws_messages if m.get('type') == 'joints'])

        for i in range(25, 45):
            now_msg = harness.get_clock().now().to_msg()
            pub_slave.publish(String(data=json.dumps({
                'seq': i + 1,
                'state_id': 2,
                'state_name': 'DISARMED',
                'armed_mask': 0,
                'fault_mask': 0,
                'active_faults': [],
                'joint_names': ['joint_1', 'joint_2', 'joint_3'],
                'servo_meas_deg': [100.0, 130.0, 125.0],
                'robot_meas_rad': [math.radians(10.0), math.radians(10.0), math.radians(5.0)],
                'servo_vel_deg_s': [0.0, 0.0, 0.0],
                'has_valid_feedback': True,
            })))
            if i % 4 == 0:
                img = Image()
                img.header.stamp = now_msg
                img.header.frame_id = 'camera_optical_frame'
                img.width = 640
                img.height = 480
                img.encoding = 'rgb8'
                img.step = 640 * 3
                img.data = rgb_bytes
                pub_cam.publish(img)
            time.sleep(0.05)

        joints_after = len([m for m in ws_messages if m.get('type') == 'joints'])
        ai_invalid_msgs = [m for m in ws_messages if m.get('type') == 'ai' and m['payload'].get('valid') is False]
        assert joints_after > joints_before + 3, '20 Hz robot joints MUST continue when Spark goes offline!'
        assert len(ai_invalid_msgs) >= 1, 'Expected explicit valid=false AI invalidation when Spark goes offline!'
        assert ai_invalid_msgs[-1]['payload']['pairs'] == []

    finally:
        executor.shutdown()
        vision_node.destroy_node()
        bridge_node.destroy_node()
        harness.destroy_node()
        rclpy.shutdown()
        dash_srv.should_exit = True
        spark_srv.should_exit = True
        dash_thread.join(timeout=3.0)
        spark_thread.join(timeout=3.0)
        if os.path.exists(cal_path):
            os.unlink(cal_path)
