#!/usr/bin/env python3
"""Main ROS 2 Jazzy node for the SURGISUTURE AI Remote Dashboard & Digital Twin Bridge.

Supports BOTH the latest bidirectional `/ws/robot` protocol and the legacy
`/ws/twin` + REST transport via `ws_transport` (`auto` | `robot` | `twin`),
strictly enforcing mutual exclusion so conflicting poses are NEVER sent through
both WebSocket interfaces simultaneously.

Architecture:
  - Runs ROS 2 subscriptions, diagnostics publishers, and safety service/action clients
    on a MultiThreadedExecutor with a ReentrantCallbackGroup.
  - Runs ALL network I/O (WebSocket, REST, camera encoding, FastAPI/Uvicorn server)
    inside a dedicated background asyncio thread.
  - A slow, disconnected, or unreachable Dashboard NEVER stalls the local 50 Hz
    physical Master-Slave control loop or opens either ESP32 serial port.
"""

from __future__ import annotations

import asyncio
import json
import logging
import math
import threading
import time
from typing import Any, Dict, List, Optional, Tuple

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
import rclpy
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image, JointState
from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool, Trigger
from surgisuture_interfaces.action import ExecuteSuturingStep
from surgisuture_interfaces.msg import HardwareStatus, SafetyState
from surgisuture_interfaces.srv import TriggerEStop
import uvicorn

from surgisuture_dashboard_bridge.camera_encoder import CameraFrameBuffer
from surgisuture_dashboard_bridge.command_server import create_command_app
from surgisuture_dashboard_bridge.config import BridgeConfig
from surgisuture_dashboard_bridge.health_monitor import CommunicationHealthMonitor
from surgisuture_dashboard_bridge.incident_detector import IncidentDetector
from surgisuture_dashboard_bridge.joint_converter import (
    ConvertedTwinState,
    JointCoordinateConverter,
    derive_arm_state_label,
    load_joint_calibration_entries,
)
from surgisuture_dashboard_bridge.rest_ingest_client import RestIngestClient
from surgisuture_dashboard_bridge.ros2_execution_adapter import (
    ROS2ExecutionAdapter,
    SimulationActionOutcome,
)
from surgisuture_dashboard_bridge.ros2_stop_adapter import ROS2StopAdapter
from surgisuture_dashboard_bridge.schemas import (
    ExecuteStitchRequest,
    RestJointsIngestPayload,
    RobotAIMessage,
    RobotAIUnavailablePayload,
    RobotCameraMessage,
    RobotIncidentMessage,
    RobotJointsMessage,
    RobotJointsPayload,
    SurgiSnapshotSummary,
    TwinPoseMessage,
    TwinPosePayload,
    VisionAIIngestPayload,
    utc_now_iso,
)
from surgisuture_dashboard_bridge.ws_robot_client import WebSocketRobotClient
from surgisuture_dashboard_bridge.ws_twin_client import WebSocketTwinClient

logger = logging.getLogger(__name__)


def _stamp_to_ns(stamp: Any) -> int:
    try:
        return int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)
    except Exception:
        return 0


class DashboardBridgeNode(Node):
    """Decoupled ROS 2 <-> Remote FastAPI Dashboard & Digital Twin communication bridge."""

    def __init__(self, **kwargs) -> None:
        super().__init__('surgisuture_dashboard_bridge', **kwargs)
        self._cb_group = ReentrantCallbackGroup()

        self._declare_bridge_parameters()
        param_dict = {name: param.value for name, param in self._parameters.items()}
        self._cfg = BridgeConfig.from_params_and_env(params=param_dict)
        self._ws_mode = self._cfg.resolved_ws_transport()  # 'robot' or 'twin' (never both!)

        cal_entries = load_joint_calibration_entries(self._cfg.joint_calibration_file)
        self._converter = JointCoordinateConverter(
            calibration=cal_entries,
            dashboard_joint_order=self._cfg.dashboard_joint_order,
            inactive_joints_deg=self._cfg.inactive_joints_deg,
            dashboard_joint_directions=self._cfg.dashboard_joint_directions,
            dashboard_joint_offsets_deg=self._cfg.dashboard_joint_offsets_deg,
            home_reference_mode=self._cfg.home_reference_mode,
            neutral_gripper_value=self._cfg.neutral_gripper_value,
            neutral_suture_progress=self._cfg.neutral_suture_progress,
        )
        self._health = CommunicationHealthMonitor(
            stale_timeout_s=self._cfg.telemetry_stale_timeout_s,
            ws_transport=self._ws_mode,
        )
        self._incidents = IncidentDetector(
            cooldown_s=self._cfg.incident_cooldown_s,
            report_saturation=self._cfg.report_saturation_incidents,
        )
        self._camera_buf = CameraFrameBuffer(
            source=self._cfg.camera_source,
            calibration_id=self._cfg.camera_calibration_id,
            calibration_state=self._cfg.camera_calibration_state,
            jpeg_quality=self._cfg.camera_jpeg_quality,
        )

        # Shared state protected by lock (ROS 2 callbacks -> asyncio workers)
        self._state_lock = threading.Lock()
        self._last_converted: Optional[ConvertedTwinState] = None
        self._last_slave_telem_mono: float = 0.0
        self._safety_state_name: str = 'UNKNOWN'
        self._command_source: str = 'NONE'
        self._software_estop: bool = False
        self._hardware_estop: bool = False
        self._active_faults: List[str] = []
        self._mission_stage_name: Optional[str] = None
        self._sim_completed_stitches: float = 0.0
        self._sim_collision_seen: bool = False
        self._active_stitch_id: Optional[int] = None
        self._last_arm_state_label: str = ''
        self._last_snapshot_stop_ts: Optional[str] = None
        self._active_action_goal_handle: Any = None

        # ROS 2 QoS profiles
        rt_qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1, reliability=ReliabilityPolicy.RELIABLE)
        status_qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=10, reliability=ReliabilityPolicy.RELIABLE)
        cam_qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)

        # Read-only bridge observability publishers
        self._health_pub = self.create_publisher(String, '/dashboard_bridge/health', status_qos)
        self._snapshot_pub = self.create_publisher(String, '/dashboard_bridge/snapshot', status_qos)
        self._diag_pub = self.create_publisher(DiagnosticArray, '/diagnostics', status_qos)

        # ROS 2 service & action clients (strictly reuses existing ROS 2 safety/mission layers)
        self._cli_comm_teleop = self.create_client(
            SetBool, '/commissioning/enable_teleop', callback_group=self._cb_group
        )
        self._cli_slave_teleop = self.create_client(
            SetBool, '/physical_slave/set_teleop_enable', callback_group=self._cb_group
        )
        self._cli_comm_estop = self.create_client(
            TriggerEStop, '/commissioning/trigger_estop', callback_group=self._cb_group
        )
        self._cli_slave_estop = self.create_client(
            TriggerEStop, '/physical_slave/trigger_estop', callback_group=self._cb_group
        )
        self._cli_sim_abort = self.create_client(
            Trigger, '/suturing/mission/abort', callback_group=self._cb_group
        )
        self._cli_fsm_abort = self.create_client(
            Trigger, '/suturing/fsm/operator_abort', callback_group=self._cb_group
        )
        self._sim_action_client = ActionClient(
            self, ExecuteSuturingStep, '/suturing/execute_step', callback_group=self._cb_group
        )

        # Stop & Execution adapters
        self._stop_adapter = ROS2StopAdapter(
            config=self._cfg,
            health=self._health,
            pause_teleop_fn=self._call_pause_teleop_async,
            trigger_estop_fn=self._call_trigger_estop_async,
            abort_sim_fn=self._call_sim_abort_async,
        )
        self._execution_adapter = ROS2ExecutionAdapter(
            config=self._cfg,
            health=self._health,
            stop_adapter=self._stop_adapter,
            sim_action_dispatch_fn=self._dispatch_sim_execute_action,
            sim_action_cancel_fn=self._cancel_sim_execute_action,
        )
        self._stop_adapter.set_cancel_execution_fn(self._execution_adapter.cancel_active_execution)

        # Instantiate EXACTLY ONE WebSocket client ('robot' OR legacy 'twin')
        self._ws_robot_client: Optional[WebSocketRobotClient] = None
        self._ws_twin_client: Optional[WebSocketTwinClient] = None
        if self._ws_mode == 'robot':
            self._ws_robot_client = WebSocketRobotClient(
                config=self._cfg,
                health=self._health,
                stop_adapter=self._stop_adapter,
                execution_adapter=self._execution_adapter,
                on_event=self._on_robot_ws_event,
            )
            active_ws_url = self._ws_robot_client.ws_url
        else:
            self._ws_twin_client = WebSocketTwinClient(
                config=self._cfg,
                health=self._health,
                on_snapshot=self._on_dashboard_snapshot,
            )
            active_ws_url = self._cfg.dashboard_ws_url

        self._rest_client = RestIngestClient(config=self._cfg, health=self._health)
        self._fastapi_app = create_command_app(
            config=self._cfg,
            health=self._health,
            stop_adapter=self._stop_adapter,
            execution_adapter=self._execution_adapter,
            extra_status_fn=self._get_bridge_status_dict,
        )

        # Subscriptions to existing audited ROS 2 workspace topics
        if self._cfg.robot_mode in ('physical_3dof', 'physical_4dof'):
            self.create_subscription(
                String, self._cfg.slave_telemetry_topic, self._on_slave_telemetry, rt_qos,
                callback_group=self._cb_group,
            )
            self.create_subscription(
                JointState, self._cfg.slave_joint_states_topic, self._on_slave_joint_states, rt_qos,
                callback_group=self._cb_group,
            )
        else:
            self.create_subscription(
                JointState, self._cfg.sim_joint_states_topic, self._on_sim_joint_states, rt_qos,
                callback_group=self._cb_group,
            )

        self.create_subscription(
            SafetyState, self._cfg.safety_state_topic, self._on_safety_state, status_qos,
            callback_group=self._cb_group,
        )
        self.create_subscription(
            String, self._cfg.safety_detail_topic, self._on_safety_detail, status_qos,
            callback_group=self._cb_group,
        )
        self.create_subscription(
            HardwareStatus, self._cfg.slave_status_topic, self._on_slave_hw_status, status_qos,
            callback_group=self._cb_group,
        )
        self.create_subscription(
            HardwareStatus, self._cfg.master_status_topic, self._on_master_hw_status, status_qos,
            callback_group=self._cb_group,
        )
        self.create_subscription(
            String, self._cfg.slave_fault_events_topic, self._on_slave_fault_event, status_qos,
            callback_group=self._cb_group,
        )
        self.create_subscription(
            String, self._cfg.mapping_diagnostics_topic, self._on_mapping_diag, rt_qos,
            callback_group=self._cb_group,
        )
        self.create_subscription(
            String, self._cfg.mission_status_topic, self._on_mission_status, status_qos,
            callback_group=self._cb_group,
        )
        self.create_subscription(
            Bool, self._cfg.collision_alarm_topic, self._on_collision_alarm, status_qos,
            callback_group=self._cb_group,
        )

        if self._cfg.enable_vision_ingest:
            self.create_subscription(
                String, self._cfg.vision_observation_topic, self._on_vision_observation, status_qos,
                callback_group=self._cb_group,
            )

        if self._cfg.enable_camera_ingest:
            self.create_subscription(
                Image, self._cfg.camera_rgb_topic, self._on_camera_rgb, cam_qos,
                callback_group=self._cb_group,
            )
            self.create_subscription(
                Image, self._cfg.camera_edges_topic, self._on_camera_edges, cam_qos,
                callback_group=self._cb_group,
            )
            self.create_subscription(
                Image, self._cfg.camera_mask_topic, self._on_camera_mask, cam_qos,
                callback_group=self._cb_group,
            )

        # 1 Hz ROS 2 health & diagnostics publisher
        self.create_timer(1.0, self._publish_health_diagnostics, callback_group=self._cb_group)

        # Start dedicated asyncio network thread (completely independent of ROS 2 spin)
        self._net_loop: Optional[asyncio.AbstractEventLoop] = None
        self._net_stop_event: Optional[asyncio.Event] = None
        self._uvicorn_server: Optional[uvicorn.Server] = None
        self._net_thread = threading.Thread(
            target=self._run_network_thread,
            name='dashboard_bridge_net',
            daemon=True,
        )
        self._net_thread.start()

        self.get_logger().info(
            f'DashboardBridgeNode started | mode={self._cfg.robot_mode} | '
            f'execution={self._cfg.execution_mode} | stop_strategy={self._cfg.stop_strategy} | '
            f'ws_transport={self._ws_mode} ({active_ws_url} @ {self._cfg.telemetry_rate_hz:.1f} Hz) | '
            f'rest={self._cfg.dashboard_base_url} | '
            f'jetson_api={self._cfg.jetson_api_host}:{self._cfg.jetson_api_port}'
        )

    def _declare_bridge_parameters(self) -> None:
        self.declare_parameter('dashboard_base_url', 'http://surgisuture-dashboard:8000')
        self.declare_parameter('dashboard_ws_url', 'ws://surgisuture-dashboard:8000/ws/twin')
        self.declare_parameter('dashboard_robot_ws_url', '')
        self.declare_parameter('ws_transport', 'auto')
        self.declare_parameter('ws_robot_joints_unit', 'rad')
        self.declare_parameter('ws_app_heartbeat_s', 15.0)
        self.declare_parameter('ws_camera_max_bytes', 262144)
        self.declare_parameter('enable_twin_pose_v2', False)
        self.declare_parameter('dashboard_api_token', '')
        self.declare_parameter('jetson_api_host', '0.0.0.0')
        self.declare_parameter('jetson_api_port', 8000)
        self.declare_parameter('jetson_api_token', '')
        self.declare_parameter('enable_command_server', True)
        self.declare_parameter('require_api_auth', True)
        self.declare_parameter('require_tailscale_source', False)
        self.declare_parameter('honor_snapshot_stop', False)
        self.declare_parameter('robot_mode', 'physical_3dof')
        self.declare_parameter('execution_mode', 'disabled')
        self.declare_parameter('stop_strategy', 'hold_pose')
        self.declare_parameter('stop_confirm_timeout_s', 2.0)
        self.declare_parameter('stop_stationary_vel_deg_s', 1.5)
        self.declare_parameter('telemetry_rate_hz', 20.0)
        self.declare_parameter('telemetry_stale_timeout_s', 1.0)
        self.declare_parameter('ws_connect_timeout_s', 5.0)
        self.declare_parameter('ws_ping_interval_s', 10.0)
        self.declare_parameter('ws_ping_timeout_s', 10.0)
        self.declare_parameter('ws_backoff_min_s', 0.5)
        self.declare_parameter('ws_backoff_max_s', 15.0)
        self.declare_parameter('rest_joints_mode', 'state_change_only')
        self.declare_parameter('rest_joints_unit', 'deg')
        self.declare_parameter('rest_joints_fallback_hz', 2.0)
        self.declare_parameter('rest_timeout_s', 3.0)
        self.declare_parameter('rest_queue_maxsize', 32)
        self.declare_parameter('joint_calibration_file', '')
        self.declare_parameter('home_reference_mode', 'calibration_ref')
        self.declare_parameter(
            'dashboard_joint_order',
            ['joint_1', 'joint_2', 'joint_3', 'joint_4', 'joint_5', 'joint_6'],
        )
        self.declare_parameter('inactive_joints_deg', [0.0, 0.0, 0.0])
        self.declare_parameter('dashboard_joint_directions', [1.0, 1.0, 1.0, 1.0, 1.0, 1.0])
        self.declare_parameter('dashboard_joint_offsets_deg', [0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
        self.declare_parameter('neutral_gripper_value', 0.0)
        self.declare_parameter('neutral_suture_progress', 0.0)
        self.declare_parameter('slave_telemetry_topic', '/physical_slave/telemetry')
        self.declare_parameter('slave_joint_states_topic', '/physical_slave/joint_states')
        self.declare_parameter('sim_joint_states_topic', '/joint_states')
        self.declare_parameter('safety_state_topic', '/hardware/safety_state')
        self.declare_parameter('safety_detail_topic', '/hardware/safety_state_detail')
        self.declare_parameter('slave_status_topic', '/hardware/esp32_slave/status')
        self.declare_parameter('master_status_topic', '/hardware/esp32_master/status')
        self.declare_parameter('slave_fault_events_topic', '/hardware/esp32_slave/fault_events')
        self.declare_parameter('mapping_diagnostics_topic', '/commissioning/mapping_diagnostics')
        self.declare_parameter('mission_status_topic', '/suturing/mission_status')
        self.declare_parameter('collision_alarm_topic', '/suturing/collision_alarm')
        self.declare_parameter('enable_vision_ingest', True)
        self.declare_parameter('vision_observation_topic', '/vision/ai_observation')
        self.declare_parameter('enable_camera_ingest', True)
        self.declare_parameter('camera_rgb_topic', '/camera/image_raw')
        self.declare_parameter('camera_edges_topic', '/vision/edges_image')
        self.declare_parameter('camera_mask_topic', '/vision/mask_image')
        self.declare_parameter('camera_source', 'rgb')
        self.declare_parameter('camera_calibration_id', 'uncalibrated')
        self.declare_parameter('camera_calibration_state', 'Non calibrée')
        self.declare_parameter('camera_rate_hz', 2.0)
        self.declare_parameter('camera_jpeg_quality', 75)
        self.declare_parameter('enable_incident_ingest', True)
        self.declare_parameter('incident_cooldown_s', 15.0)
        self.declare_parameter('report_saturation_incidents', False)

    # -------------------------------------------------------------------------
    # ROS 2 Telemetry & Status Callbacks (strictly non-blocking, O(1))
    # -------------------------------------------------------------------------
    def _push_converted_pose(self, converted: ConvertedTwinState) -> None:
        if self._ws_robot_client is not None:
            pos = (
                converted.joints_rad
                if self._cfg.ws_robot_joints_unit == 'rad'
                else converted.joints_deg
            )
            robot_msg = RobotJointsMessage(
                type='joints',
                payload=RobotJointsPayload(
                    position=pos,
                    unit=self._cfg.ws_robot_joints_unit,
                    gripper=converted.gripper,
                ),
            )
            self._ws_robot_client.update_latest_joints(robot_msg)
        elif self._ws_twin_client is not None:
            twin_msg = TwinPoseMessage(
                type='twin_pose',
                payload=TwinPosePayload(
                    joints_deg=converted.joints_deg,
                    gripper=converted.gripper,
                    suture_progress=converted.suture_progress,
                ),
            )
            self._ws_twin_client.update_latest_pose(twin_msg)

        self._health.record_valid_telemetry(converted.source_kind)

        emit_rest = False
        label = ''
        with self._state_lock:
            self._last_converted = converted
            label = derive_arm_state_label(
                robot_mode=self._cfg.robot_mode,
                safety_state_name=self._safety_state_name,
                command_source=self._command_source,
                software_estop=self._software_estop,
                hardware_estop=self._hardware_estop,
                active_faults=self._active_faults,
                data_stale=False,
                mission_stage_name=self._mission_stage_name,
            )
            if self._cfg.rest_joints_mode == 'state_change_only' and label != self._last_arm_state_label:
                self._last_arm_state_label = label
                emit_rest = True

        # Avoid duplicate REST pose pushes while /ws/robot is the active primary pose stream
        if emit_rest and self._ws_mode == 'twin':
            self._enqueue_rest_joints(converted, label)

    def _enqueue_rest_joints(self, converted: ConvertedTwinState, label: str) -> None:
        position = converted.joints_rad if self._cfg.rest_joints_unit == 'rad' else converted.joints_deg
        payload = RestJointsIngestPayload(
            position=position,
            unit=self._cfg.rest_joints_unit,
            gripper=converted.gripper,
            suture_progress=converted.suture_progress,
            arm_state_label=label,
            stamp=utc_now_iso(),
        )
        self._rest_client.enqueue_joints(payload)

    def _on_slave_telemetry(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
        except json.JSONDecodeError:
            return

        now = time.monotonic()
        vel_list = data.get('servo_vel_deg_s', [])
        max_vel = max((abs(float(v)) for v in vel_list if v is not None and math.isfinite(float(v))), default=0.0)
        state_name = str(data.get('state_name', 'UNKNOWN'))
        armed_mask = int(data.get('armed_mask', 0))
        self._stop_adapter.update_slave_motion_state(state_name, armed_mask, max_vel)

        with self._state_lock:
            self._last_slave_telem_mono = now
            if self._safety_state_name == 'UNKNOWN':
                self._safety_state_name = state_name

        if self._cfg.enable_incident_ingest:
            faults = data.get('active_faults', [])
            if isinstance(faults, list) and faults:
                self._emit_fault_incidents(faults, state_name == 'ESTOP', False)

        # Convert ACTUAL physical MG996R analog feedback ONLY (never requested targets!)
        converted = self._converter.convert_from_physical_telemetry(data)
        if converted is None:
            self._health.record_invalid_feedback()
            return
        for warn in converted.warnings:
            self.get_logger().warn(warn, throttle_duration_sec=5.0)
        self._push_converted_pose(converted)

    def _on_slave_joint_states(self, msg: JointState) -> None:
        with self._state_lock:
            if self._last_slave_telem_mono > 0.0 and (time.monotonic() - self._last_slave_telem_mono) < 0.5:
                return
        converted = self._converter.convert_from_urdf_joint_state(
            msg.name, msg.position, is_simulation=False
        )
        if converted is None:
            self._health.record_invalid_feedback()
            return
        self._push_converted_pose(converted)

    def _on_sim_joint_states(self, msg: JointState) -> None:
        with self._state_lock:
            sp = self._sim_completed_stitches
        converted = self._converter.convert_from_urdf_joint_state(
            msg.name, msg.position, is_simulation=True, suture_progress=sp
        )
        if converted is None:
            self._health.record_invalid_feedback()
            return
        self._push_converted_pose(converted)

    def _on_safety_state(self, msg: SafetyState) -> None:
        mode_map = {
            SafetyState.MODE_DISARMED: 'DISARMED',
            SafetyState.MODE_SIMULATION: 'SIMULATION',
            SafetyState.MODE_TELEOP_SUPERVISED: 'TELEOPERATION',
            SafetyState.MODE_AUTONOMOUS_SUPERVISED: 'AUTONOMOUS',
            SafetyState.MODE_FAULT: 'FAULT',
            SafetyState.MODE_ESTOP: 'ESTOP',
        }
        mode_name = mode_map.get(msg.mode, 'UNKNOWN')
        with self._state_lock:
            self._software_estop = bool(msg.software_estop_active)
            self._hardware_estop = bool(msg.hardware_estop_active)
            self._active_faults = list(msg.active_faults)
            if self._safety_state_name == 'UNKNOWN' or mode_name in ('FAULT', 'ESTOP'):
                self._safety_state_name = mode_name
            effective_name = self._safety_state_name

        self._stop_adapter.update_safety_state(
            state_name=effective_name,
            motion_permitted=bool(msg.motion_permitted),
            software_estop=bool(msg.software_estop_active),
            hardware_estop=bool(msg.hardware_estop_active),
        )
        if self._cfg.enable_incident_ingest:
            self._emit_fault_incidents(
                msg.active_faults,
                bool(msg.software_estop_active),
                bool(msg.hardware_estop_active),
            )

    def _on_safety_detail(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        state_name = str(data.get('state_name', 'UNKNOWN'))
        cmd_source = str(data.get('command_source', 'NONE'))
        armed_mask = int(data.get('armed_mask', 0))
        faults = data.get('active_faults', [])
        with self._state_lock:
            self._safety_state_name = state_name
            self._command_source = cmd_source
            if isinstance(faults, list):
                self._active_faults = [str(x) for x in faults]
            sw_e = self._software_estop or (state_name == 'ESTOP')
            hw_e = self._hardware_estop
        self._stop_adapter.update_safety_state(
            state_name=state_name,
            motion_permitted=(state_name == 'TELEOPERATION' and not faults),
            software_estop=sw_e,
            hardware_estop=hw_e,
            armed_mask=armed_mask,
        )

    def _dispatch_incident(self, inc: Any) -> None:
        if self._ws_robot_client is not None:
            self._ws_robot_client.enqueue_incident(RobotIncidentMessage(type='incident', payload=inc))
        else:
            self._rest_client.enqueue_incident(inc)

    def _on_slave_hw_status(self, msg: HardwareStatus) -> None:
        if not self._cfg.enable_incident_ingest:
            return
        with self._state_lock:
            stitch_id = self._active_stitch_id
        inc = self._incidents.evaluate_hardware_status(
            'slave', bool(msg.watchdog_triggered), msg.status_message, stitch_id=stitch_id
        )
        if inc is not None:
            self._dispatch_incident(inc)

    def _on_master_hw_status(self, msg: HardwareStatus) -> None:
        if not self._cfg.enable_incident_ingest:
            return
        with self._state_lock:
            stitch_id = self._active_stitch_id
        inc = self._incidents.evaluate_hardware_status(
            'master', bool(msg.watchdog_triggered), msg.status_message, stitch_id=stitch_id
        )
        if inc is not None:
            self._dispatch_incident(inc)

    def _on_slave_fault_event(self, msg: String) -> None:
        if not self._cfg.enable_incident_ingest:
            return
        try:
            data = json.loads(msg.data)
            raw = str(data.get('raw', ''))
            parts = raw.split(',')
            code = parts[3] if len(parts) >= 4 else raw
            if code:
                self._emit_fault_incidents([code], 'ESTOP' in code.upper(), False)
        except Exception:
            pass

    def _on_mapping_diag(self, msg: String) -> None:
        if not (self._cfg.enable_incident_ingest and self._cfg.report_saturation_incidents):
            return
        try:
            data = json.loads(msg.data)
            clamped = [bool(x) for x in data.get('clamped', [])]
            reasons = [str(x) for x in data.get('saturation_reasons', [])]
        except Exception:
            return
        with self._state_lock:
            stitch_id = self._active_stitch_id
        inc = self._incidents.evaluate_saturation(clamped, reasons, stitch_id=stitch_id)
        if inc is not None:
            self._dispatch_incident(inc)

    def _on_mission_status(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        stage = data.get('stage') or data.get('state_name')
        halted = bool(data.get('error_halted', False) or data.get('motion_halted', False))
        completed_pairs = data.get('completed_pairs')
        with self._state_lock:
            if stage:
                self._mission_stage_name = str(stage)
            if isinstance(completed_pairs, int):
                self._sim_completed_stitches = float(max(0, min(9, completed_pairs)))
            elif isinstance(completed_pairs, list):
                self._sim_completed_stitches = float(max(0, min(9, len(completed_pairs))))
        self._stop_adapter.update_sim_mission_state(halted=halted)

    def _on_collision_alarm(self, msg: Bool) -> None:
        with self._state_lock:
            if msg.data:
                self._sim_collision_seen = True
            stitch_id = self._active_stitch_id
        if not self._cfg.enable_incident_ingest:
            return
        inc = self._incidents.evaluate_collision_alarm(bool(msg.data), stitch_id=stitch_id)
        if inc is not None:
            self._dispatch_incident(inc)

    def _on_vision_observation(self, msg: String) -> None:
        """Validate real Vision AI JSON observations and forward via /ws/robot or REST /api/ingest/ai.

        Accepts either a full `VisionAIIngestPayload` or an explicit invalidation
        `RobotAIUnavailablePayload` (`{"obs_key": ..., "valid": false, "pairs": []}`).
        """
        try:
            raw = json.loads(msg.data)
        except Exception as exc:
            self.get_logger().warn(f'Rejected non-JSON /vision/ai_observation: {exc}', throttle_duration_sec=5.0)
            return

        if not isinstance(raw, dict):
            return

        # 1. Try full Dashboard VisionAIIngestPayload first
        full_obs: Optional[VisionAIIngestPayload] = None
        unavail_obs: Optional[RobotAIUnavailablePayload] = None
        try:
            full_obs = VisionAIIngestPayload.model_validate(raw)
        except Exception:
            if raw.get('valid') is False:
                try:
                    unavail_obs = RobotAIUnavailablePayload.model_validate({
                        'obs_key': raw.get('obs_key', 'obs-invalid'),
                        'valid': False,
                        'pairs': [],
                        'reject_reasons': raw.get('reject_reasons', []),
                    })
                except Exception as exc2:
                    self.get_logger().warn(
                        f'Rejected invalid /vision/ai_observation payload: {exc2}',
                        throttle_duration_sec=5.0,
                    )
                    return
            else:
                self.get_logger().warn(
                    'Rejected /vision/ai_observation failing VisionAIIngestPayload schema validation',
                    throttle_duration_sec=5.0,
                )
                return

        if self._ws_robot_client is not None:
            payload_obj = full_obs if full_obs is not None else unavail_obs
            assert payload_obj is not None
            self._ws_robot_client.enqueue_ai(RobotAIMessage(type='ai', payload=payload_obj))
        elif full_obs is not None:
            self._rest_client.enqueue_ai(full_obs)

    def _on_camera_rgb(self, msg: Image) -> None:
        self._camera_buf.update_rgb(
            msg.width, msg.height, msg.encoding, msg.step, bytes(msg.data), stamp_ns=_stamp_to_ns(msg.header.stamp)
        )

    def _on_camera_edges(self, msg: Image) -> None:
        self._camera_buf.update_edges(
            msg.width, msg.height, msg.encoding, msg.step, bytes(msg.data), stamp_ns=_stamp_to_ns(msg.header.stamp)
        )

    def _on_camera_mask(self, msg: Image) -> None:
        self._camera_buf.update_mask(
            msg.width, msg.height, msg.encoding, msg.step, bytes(msg.data), stamp_ns=_stamp_to_ns(msg.header.stamp)
        )

    def _emit_fault_incidents(
        self,
        faults: List[str],
        software_estop: bool,
        hardware_estop: bool,
    ) -> None:
        with self._state_lock:
            stitch_id = self._active_stitch_id
        for inc in self._incidents.evaluate_safety_faults(
            faults,
            software_estop=software_estop,
            hardware_estop=hardware_estop,
            stitch_id=stitch_id,
        ):
            self._dispatch_incident(inc)

    def _on_robot_ws_event(self, mtype: str, payload: Dict[str, Any]) -> None:
        out = String()
        out.data = json.dumps({'transport': 'robot', 'type': mtype, 'payload': payload})
        self._snapshot_pub.publish(out)

    def _on_dashboard_snapshot(self, summary: SurgiSnapshotSummary, _raw: Dict[str, Any]) -> None:
        """Process inbound Dashboard SurgiSnapshot WITHOUT executing automatic robot motion."""
        with self._state_lock:
            if summary.execution_stitch_id is not None:
                self._active_stitch_id = summary.execution_stitch_id
            prev_stop_ts = self._last_snapshot_stop_ts
            new_stop_ts = summary.stop_requested_at
            self._last_snapshot_stop_ts = new_stop_ts

        out = String()
        out.data = summary.model_dump_json()
        self._snapshot_pub.publish(out)

        if new_stop_ts and new_stop_ts != prev_stop_ts:
            self.get_logger().warn(
                f'Observed Dashboard snapshot stop.requested_at={new_stop_ts} '
                f'(honor_snapshot_stop={self._cfg.honor_snapshot_stop})'
            )
            if self._cfg.honor_snapshot_stop and self._net_loop is not None:
                asyncio.run_coroutine_threadsafe(
                    self._stop_adapter.request_stop(f'Snapshot stop.requested_at={new_stop_ts}'),
                    self._net_loop,
                )

    # -------------------------------------------------------------------------
    # ROS 2 Async Service & Action Wrappers (invoked from FastAPI & WS adapters)
    # -------------------------------------------------------------------------
    async def _call_ros_service(self, client: Any, request: Any, timeout_s: float = 1.5) -> Tuple[bool, Any]:
        if not client.service_is_ready():
            ready = await asyncio.to_thread(client.wait_for_service, 0.3)
            if not ready:
                return False, None
        future = client.call_async(request)
        deadline = time.monotonic() + timeout_s
        while not future.done():
            if time.monotonic() >= deadline:
                return False, None
            await asyncio.sleep(0.02)
        try:
            return True, future.result()
        except Exception:
            return False, None

    async def _call_pause_teleop_async(self) -> Tuple[bool, str]:
        req = SetBool.Request(data=False)
        ok, res = await self._call_ros_service(self._cli_comm_teleop, req)
        if ok and res is not None:
            return bool(res.success), str(res.message)
        ok2, res2 = await self._call_ros_service(self._cli_slave_teleop, req)
        if ok2 and res2 is not None:
            return bool(res2.success), str(res2.message)
        return False, 'No ROS 2 teleop pause service available'

    async def _call_trigger_estop_async(self, reason: str) -> Tuple[bool, str]:
        req = TriggerEStop.Request(engage=True, reason=reason)
        ok, res = await self._call_ros_service(self._cli_comm_estop, req)
        if ok and res is not None:
            return bool(res.success), str(res.message)
        ok2, res2 = await self._call_ros_service(self._cli_slave_estop, req)
        if ok2 and res2 is not None:
            return bool(res2.success), str(res2.message)
        return False, 'No ROS 2 TriggerEStop service available'

    async def _call_sim_abort_async(self, _reason: str) -> Tuple[bool, str]:
        req = Trigger.Request()
        ok1, res1 = await self._call_ros_service(self._cli_sim_abort, req)
        ok2, res2 = await self._call_ros_service(self._cli_fsm_abort, req)
        if ok1 and res1 is not None:
            return bool(res1.success), str(res1.message)
        if ok2 and res2 is not None:
            return bool(res2.success), str(res2.message)
        return False, 'No simulation mission abort service available'

    async def _dispatch_sim_execute_action(
        self,
        req: ExecuteStitchRequest,
        timeout_s: float,
    ) -> SimulationActionOutcome:
        ready = await asyncio.to_thread(self._sim_action_client.wait_for_server, 1.5)
        if not ready:
            return SimulationActionOutcome(
                accepted=False,
                succeeded=False,
                message='ROS 2 /suturing/execute_step action server unavailable',
            )

        goal = ExecuteSuturingStep.Goal()
        goal.step_id = int(req.stitch_id)
        goal.require_operator_confirmation = False
        goal.target_pair.header.stamp = self.get_clock().now().to_msg()
        goal.target_pair.header.frame_id = 'support'
        goal.target_pair.pair_index = int(req.stitch_id)
        goal.target_pair.entry_point.x = req.entry.x_m
        goal.target_pair.entry_point.y = req.entry.y_m
        goal.target_pair.entry_point.z = req.entry.z_m
        goal.target_pair.exit_point.x = req.exit.x_m
        goal.target_pair.exit_point.y = req.exit.y_m
        goal.target_pair.exit_point.z = req.exit.z_m
        goal.target_pair.surface_normal.z = 1.0
        goal.target_pair.confidence = 1.0
        goal.target_pair.operator_approved = True

        with self._state_lock:
            self._sim_collision_seen = False

        send_fut = self._sim_action_client.send_goal_async(goal)
        deadline = time.monotonic() + min(5.0, timeout_s)
        while not send_fut.done():
            if time.monotonic() >= deadline:
                return SimulationActionOutcome(accepted=False, succeeded=False, timed_out=True)
            await asyncio.sleep(0.02)

        goal_handle = send_fut.result()
        if goal_handle is None or not goal_handle.accepted:
            return SimulationActionOutcome(accepted=False, succeeded=False, message='Goal rejected')

        with self._state_lock:
            self._active_action_goal_handle = goal_handle

        res_fut = goal_handle.get_result_async()
        res_deadline = time.monotonic() + timeout_s
        try:
            while not res_fut.done():
                if time.monotonic() >= res_deadline:
                    await self._cancel_sim_execute_action()
                    return SimulationActionOutcome(accepted=True, succeeded=False, timed_out=True)
                await asyncio.sleep(0.05)
            wrapped = res_fut.result()
            with self._state_lock:
                collided = self._sim_collision_seen
            return SimulationActionOutcome(
                accepted=True,
                succeeded=bool(wrapped.result.success),
                collision=collided,
                message=str(wrapped.result.message),
            )
        finally:
            with self._state_lock:
                self._active_action_goal_handle = None

    async def _cancel_sim_execute_action(self) -> bool:
        with self._state_lock:
            gh = self._active_action_goal_handle
        if gh is None:
            return False
        fut = gh.cancel_goal_async()
        deadline = time.monotonic() + 1.5
        while not fut.done() and time.monotonic() < deadline:
            await asyncio.sleep(0.02)
        return fut.done()

    # -------------------------------------------------------------------------
    # Background Asyncio Network Thread
    # -------------------------------------------------------------------------
    def _run_network_thread(self) -> None:
        loop = asyncio.new_event_loop()
        asyncio.set_event_loop(loop)
        self._net_loop = loop
        try:
            loop.run_until_complete(self._network_main())
        except Exception as exc:
            self.get_logger().error(f'Dashboard bridge network thread terminated with error: {exc}')
        finally:
            loop.close()

    async def _network_main(self) -> None:
        self._net_stop_event = asyncio.Event()
        ws_coro = (
            self._ws_robot_client.run()
            if self._ws_robot_client is not None
            else self._ws_twin_client.run()  # type: ignore[union-attr]
        )
        tasks = [
            asyncio.create_task(ws_coro, name=f'ws_{self._ws_mode}_client'),
            asyncio.create_task(self._rest_client.run(), name='rest_ingest_client'),
            asyncio.create_task(self._camera_loop(), name='camera_ingest_loop'),
            asyncio.create_task(self._rest_joints_fallback_loop(), name='rest_joints_fallback'),
        ]
        if self._cfg.enable_command_server:
            uv_cfg = uvicorn.Config(
                app=self._fastapi_app,
                host=self._cfg.jetson_api_host,
                port=self._cfg.jetson_api_port,
                log_level='warning',
                access_log=False,
                loop='asyncio',
            )
            self._uvicorn_server = uvicorn.Server(uv_cfg)
            self._uvicorn_server.install_signal_handlers = lambda: None  # type: ignore[method-assign]
            tasks.append(asyncio.create_task(self._uvicorn_server.serve(), name='jetson_fastapi_server'))

        try:
            await asyncio.gather(*tasks)
        except asyncio.CancelledError:
            pass

    async def _camera_loop(self) -> None:
        assert self._net_stop_event is not None
        period_s = 1.0 / max(0.1, float(self._cfg.camera_rate_hz))
        while not self._net_stop_event.is_set():
            if self._cfg.enable_camera_ingest:
                try:
                    built = await asyncio.to_thread(self._camera_buf.build_latest_payload)
                    if built is not None:
                        payload, payload_bytes, fps = built
                        self._health.record_camera_payload(payload_bytes, fps)
                        if self._ws_robot_client is not None:
                            self._ws_robot_client.enqueue_camera(
                                RobotCameraMessage(type='camera', payload=payload)
                            )
                        else:
                            self._rest_client.enqueue_camera(payload)
                except Exception as exc:
                    self.get_logger().warn(f'Camera encode error: {exc}', throttle_duration_sec=5.0)
            try:
                await asyncio.wait_for(self._net_stop_event.wait(), timeout=period_s)
            except asyncio.TimeoutError:
                pass

    async def _rest_joints_fallback_loop(self) -> None:
        assert self._net_stop_event is not None
        period_s = 1.0 / max(0.2, float(self._cfg.rest_joints_fallback_hz))
        while not self._net_stop_event.is_set():
            if self._cfg.rest_joints_mode == 'fallback' and not self._health.ws_connected:
                if not self._health.is_telemetry_stale():
                    with self._state_lock:
                        conv = self._last_converted
                        label = derive_arm_state_label(
                            robot_mode=self._cfg.robot_mode,
                            safety_state_name=self._safety_state_name,
                            command_source=self._command_source,
                            software_estop=self._software_estop,
                            hardware_estop=self._hardware_estop,
                            active_faults=self._active_faults,
                            data_stale=False,
                            mission_stage_name=self._mission_stage_name,
                        )
                    if conv is not None:
                        self._enqueue_rest_joints(conv, label)
            try:
                await asyncio.wait_for(self._net_stop_event.wait(), timeout=period_s)
            except asyncio.TimeoutError:
                pass

    # -------------------------------------------------------------------------
    # Diagnostics & Shutdown
    # -------------------------------------------------------------------------
    def _get_bridge_status_dict(self) -> Dict[str, Any]:
        with self._state_lock:
            conv = self._last_converted
            snap = self._ws_twin_client.get_latest_snapshot() if self._ws_twin_client is not None else None
            welcome = self._ws_robot_client.get_last_welcome() if self._ws_robot_client is not None else None
            return {
                'ws_transport': self._ws_mode,
                'safety_state_name': self._safety_state_name,
                'command_source': self._command_source,
                'arm_state_label': derive_arm_state_label(
                    robot_mode=self._cfg.robot_mode,
                    safety_state_name=self._safety_state_name,
                    command_source=self._command_source,
                    software_estop=self._software_estop,
                    hardware_estop=self._hardware_estop,
                    active_faults=self._active_faults,
                    data_stale=self._health.is_telemetry_stale(),
                    mission_stage_name=self._mission_stage_name,
                ),
                'last_pose': (
                    {
                        'joints_deg': conv.joints_deg,
                        'joints_rad': conv.joints_rad,
                        'joint_order': conv.joint_order,
                        'is_physical_measurement': conv.is_physical_measurement,
                        'gripper': conv.gripper,
                        'gripper_is_measured': conv.gripper_is_measured,
                        'suture_progress': conv.suture_progress,
                        'suture_progress_is_measured': conv.suture_progress_is_measured,
                        'source_kind': conv.source_kind,
                    }
                    if conv is not None
                    else None
                ),
                'dashboard_snapshot': snap.model_dump() if snap is not None else None,
                'robot_ws_welcome': welcome,
            }

    def _publish_health_diagnostics(self) -> None:
        snap = self._health.snapshot()
        bridge_info = self._get_bridge_status_dict()

        hmsg = String()
        hmsg.data = json.dumps({'health': snap, 'bridge': bridge_info})
        self._health_pub.publish(hmsg)

        diag = DiagnosticArray()
        diag.header.stamp = self.get_clock().now().to_msg()
        st = DiagnosticStatus()
        st.name = 'surgisuture_dashboard_bridge: network_telemetry'
        st.hardware_id = (
            self._ws_robot_client.ws_url
            if self._ws_robot_client is not None
            else self._cfg.dashboard_ws_url
        )

        if snap['websocket']['connected'] and not snap['telemetry']['data_stale']:
            st.level = DiagnosticStatus.OK
            st.message = f'Connected ({self._ws_mode}) @ {snap["websocket"]["tx_rate_hz"]:.1f} Hz'
        elif snap['websocket']['connected']:
            st.level = DiagnosticStatus.WARN
            st.message = f'Connected ({self._ws_mode}); waiting for fresh physical Slave telemetry'
        else:
            st.level = DiagnosticStatus.WARN
            st.message = f'Dashboard WS ({self._ws_mode}) disconnected ({snap["websocket"]["last_error"] or "reconnecting"})'

        st.values = [
            KeyValue(key='ws_transport', value=self._ws_mode),
            KeyValue(key='robot_mode', value=self._cfg.robot_mode),
            KeyValue(key='execution_mode', value=self._cfg.execution_mode),
            KeyValue(key='ws_connected', value=str(snap['websocket']['connected'])),
            KeyValue(key='ws_welcome_received', value=str(snap['websocket']['welcome_received'])),
            KeyValue(key='ws_ack_count', value=str(snap['websocket']['ack_count'])),
            KeyValue(key='ws_tx_frames', value=str(snap['websocket']['tx_frames'])),
            KeyValue(key='ws_tx_rate_hz', value=str(snap['websocket']['tx_rate_hz'])),
            KeyValue(key='ws_tx_rate_kbps', value=str(snap['websocket']['tx_rate_kbps'])),
            KeyValue(key='ws_last_rtt_ms', value=str(snap['websocket']['last_rtt_ms'])),
            KeyValue(key='telemetry_stale', value=str(snap['telemetry']['data_stale'])),
            KeyValue(key='telemetry_age_ms', value=str(snap['telemetry']['last_valid_age_ms'])),
            KeyValue(key='camera_rate_kbps', value=str(snap['camera_bandwidth']['rate_kbps'])),
            KeyValue(key='stop_latched', value=str(self._stop_adapter.stop_latched)),
        ]
        diag.status.append(st)
        self._diag_pub.publish(diag)

    def destroy_node(self) -> None:
        self.get_logger().info('Shutting down DashboardBridgeNode...')
        if self._net_loop is not None and not self._net_loop.is_closed():
            if self._net_stop_event is not None:
                self._net_loop.call_soon_threadsafe(self._net_stop_event.set)
            if self._ws_robot_client is not None:
                self._ws_robot_client.request_stop()
            if self._ws_twin_client is not None:
                self._net_loop.call_soon_threadsafe(self._ws_twin_client.request_stop)
            self._rest_client.request_stop()
            if self._uvicorn_server is not None:
                self._uvicorn_server.should_exit = True
        if self._net_thread.is_alive():
            self._net_thread.join(timeout=3.0)
        super().destroy_node()


def main(args: Optional[List[str]] = None) -> None:
    logging.basicConfig(level=logging.INFO, format='[%(levelname)s] [%(name)s] %(message)s')
    rclpy.init(args=args)
    node = DashboardBridgeNode()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
