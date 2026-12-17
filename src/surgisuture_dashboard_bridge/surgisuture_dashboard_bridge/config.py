"""Configuration model and environment-variable loader for surgisuture_dashboard_bridge.

All remote Dashboard URLs, ports, security tokens, transport modes, and operating
modes are configurable via environment variables and ROS 2 parameters.
Supports both the latest bidirectional `/ws/robot` protocol and the legacy
`/ws/twin` transport (never transmitting conflicting poses on both simultaneously).
"""

from __future__ import annotations

from dataclasses import dataclass, field
import os
from typing import Any, Dict, List, Mapping, Optional
from urllib.parse import urlparse

VALID_ROBOT_MODES = ('physical_3dof', 'physical_4dof', 'simulation')
VALID_EXECUTION_MODES = ('disabled', 'simulation')
VALID_STOP_STRATEGIES = ('hold_pose', 'estop_inhibit')
VALID_REST_JOINTS_MODES = ('disabled', 'fallback', 'state_change_only')
VALID_HOME_REF_MODES = ('calibration_ref', 'session_home')
VALID_WS_TRANSPORTS = ('auto', 'robot', 'twin')
DEFAULT_JOINT_ORDER = ['joint_1', 'joint_2', 'joint_3', 'joint_4', 'joint_5', 'joint_6']


def _parse_bool(val: Any, default: bool) -> bool:
    if val is None:
        return default
    if isinstance(val, bool):
        return val
    text = str(val).strip().lower()
    if text in ('1', 'true', 'yes', 'on'):
        return True
    if text in ('0', 'false', 'no', 'off'):
        return False
    return default


def _parse_float(val: Any, default: float) -> float:
    if val is None or val == '':
        return default
    return float(val)


def _parse_int(val: Any, default: int) -> int:
    if val is None or val == '':
        return default
    return int(val)


def _parse_float_list(val: Any, expected_len: int, default: List[float]) -> List[float]:
    if val is None or val == '':
        return list(default)
    if isinstance(val, (list, tuple)):
        items = [float(x) for x in val]
    else:
        items = [float(tok.strip()) for tok in str(val).split(',') if tok.strip()]
    if len(items) != expected_len:
        raise ValueError(f'Expected {expected_len} floats, got {len(items)}: {items}')
    return items


def _parse_str_list(val: Any, expected_len: int, default: List[str]) -> List[str]:
    if val is None or val == '':
        return list(default)
    if isinstance(val, (list, tuple)):
        items = [str(x).strip() for x in val]
    else:
        items = [tok.strip() for tok in str(val).split(',') if tok.strip()]
    if len(items) != expected_len:
        raise ValueError(f'Expected {expected_len} strings, got {len(items)}: {items}')
    return items


def derive_ws_url(base_url: str, path: str = '/ws/twin') -> str:
    """Derive ws(s)://<host>:<port><path> from an http(s) DASHBOARD_BASE_URL."""
    parsed = urlparse(base_url.strip())
    scheme = 'wss' if parsed.scheme == 'https' else 'ws'
    netloc = parsed.netloc or parsed.path.rstrip('/')
    clean_path = path if path.startswith('/') else f'/{path}'
    return f'{scheme}://{netloc}{clean_path}'


def derive_robot_ws_url(base_url: str) -> str:
    """Derive ws(s)://<host>:<port>/ws/robot from an http(s) DASHBOARD_BASE_URL."""
    return derive_ws_url(base_url, path='/ws/robot')


@dataclass
class BridgeConfig:
    """Complete runtime configuration for the SURGISUTURE AI Dashboard Bridge."""

    # Remote Dashboard (Tailscale MagicDNS or 100.x.y.z IP — never hardcoded LAN IP)
    dashboard_base_url: str = 'http://surgisuture-dashboard:8000'
    dashboard_ws_url: str = 'ws://surgisuture-dashboard:8000/ws/twin'
    dashboard_robot_ws_url: str = ''
    ws_transport: str = 'auto'  # 'auto' | 'robot' | 'twin' (never runs both simultaneously!)
    ws_robot_joints_unit: str = 'rad'  # 'rad' (documented /ws/robot default) | 'deg'
    ws_app_heartbeat_s: float = 15.0
    ws_camera_max_bytes: int = 262144
    enable_twin_pose_v2: bool = False  # Strictly disabled until remote Dashboard confirms v2 contract!
    dashboard_api_token: str = ''

    # Jetson FastAPI command server
    jetson_api_host: str = '0.0.0.0'
    jetson_api_port: int = 8000
    jetson_api_token: str = ''
    enable_command_server: bool = True
    require_api_auth: bool = True
    require_tailscale_source: bool = False
    honor_snapshot_stop: bool = False

    # Operating & safety mode
    robot_mode: str = 'physical_3dof'
    execution_mode: str = 'disabled'
    stop_strategy: str = 'hold_pose'
    stop_confirm_timeout_s: float = 2.0
    stop_stationary_vel_deg_s: float = 1.5

    # Telemetry timing & resilience
    telemetry_rate_hz: float = 20.0
    telemetry_stale_timeout_s: float = 1.0
    ws_connect_timeout_s: float = 5.0
    ws_ping_interval_s: float = 10.0
    ws_ping_timeout_s: float = 10.0
    ws_backoff_min_s: float = 0.5
    ws_backoff_max_s: float = 15.0

    # REST ingestion policy
    rest_joints_mode: str = 'state_change_only'
    rest_joints_unit: str = 'deg'
    rest_joints_fallback_hz: float = 2.0
    rest_timeout_s: float = 3.0
    rest_queue_maxsize: int = 32

    # Joint conversion & visualization references
    joint_calibration_file: str = ''
    home_reference_mode: str = 'calibration_ref'
    dashboard_joint_order: List[str] = field(default_factory=lambda: list(DEFAULT_JOINT_ORDER))
    inactive_joints_deg: List[float] = field(default_factory=lambda: [0.0, 0.0, 0.0])
    dashboard_joint_directions: List[float] = field(default_factory=lambda: [1.0, 1.0, 1.0, 1.0, 1.0, 1.0])
    dashboard_joint_offsets_deg: List[float] = field(default_factory=lambda: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
    neutral_gripper_value: float = 0.0
    neutral_suture_progress: float = 0.0

    # Audited ROS 2 topics
    slave_telemetry_topic: str = '/physical_slave/telemetry'
    slave_joint_states_topic: str = '/physical_slave/joint_states'
    sim_joint_states_topic: str = '/joint_states'
    safety_state_topic: str = '/hardware/safety_state'
    safety_detail_topic: str = '/hardware/safety_state_detail'
    slave_status_topic: str = '/hardware/esp32_slave/status'
    master_status_topic: str = '/hardware/esp32_master/status'
    slave_fault_events_topic: str = '/hardware/esp32_slave/fault_events'
    mapping_diagnostics_topic: str = '/commissioning/mapping_diagnostics'
    mission_status_topic: str = '/suturing/mission_status'
    collision_alarm_topic: str = '/suturing/collision_alarm'

    # Optional Vision AI & Camera ingestion
    enable_vision_ingest: bool = True
    vision_observation_topic: str = '/vision/ai_observation'
    enable_camera_ingest: bool = True
    camera_rgb_topic: str = '/camera/image_raw'
    camera_edges_topic: str = '/vision/edges_image'
    camera_mask_topic: str = '/vision/mask_image'
    camera_source: str = 'rgb'
    camera_calibration_id: str = 'uncalibrated'
    camera_calibration_state: str = 'Non calibrée'
    camera_rate_hz: float = 2.0
    camera_jpeg_quality: int = 75

    # Incident reporting
    enable_incident_ingest: bool = True
    incident_cooldown_s: float = 15.0
    report_saturation_incidents: bool = False

    def resolved_ws_transport(self) -> str:
        """Resolve effective single WebSocket transport ('robot' or 'twin'). Never both."""
        if self.ws_transport in ('robot', 'twin'):
            return self.ws_transport
        if self.dashboard_robot_ws_url:
            return 'robot'
        if urlparse(self.dashboard_ws_url).path.rstrip('/').endswith('/ws/robot'):
            return 'robot'
        return 'twin'

    def resolved_robot_ws_url(self) -> str:
        """Return effective /ws/robot endpoint URL."""
        if self.dashboard_robot_ws_url:
            return self.dashboard_robot_ws_url
        if urlparse(self.dashboard_ws_url).path.rstrip('/').endswith('/ws/robot'):
            return self.dashboard_ws_url
        return derive_robot_ws_url(self.dashboard_base_url)

    def validate(self) -> None:
        """Enforce strict safety and network invariants on configuration."""
        base_scheme = urlparse(self.dashboard_base_url).scheme
        if base_scheme not in ('http', 'https'):
            raise ValueError(f'dashboard_base_url must use http or https, got: {self.dashboard_base_url}')
        ws_scheme = urlparse(self.dashboard_ws_url).scheme
        if ws_scheme not in ('ws', 'wss'):
            raise ValueError(f'dashboard_ws_url must use ws or wss, got: {self.dashboard_ws_url}')
        if self.dashboard_robot_ws_url:
            r_scheme = urlparse(self.dashboard_robot_ws_url).scheme
            if r_scheme not in ('ws', 'wss'):
                raise ValueError(
                    f'dashboard_robot_ws_url must use ws or wss, got: {self.dashboard_robot_ws_url}'
                )

        if self.ws_transport not in VALID_WS_TRANSPORTS:
            raise ValueError(f'Invalid ws_transport={self.ws_transport!r}; allowed: {VALID_WS_TRANSPORTS}')
        if self.ws_robot_joints_unit not in ('rad', 'deg'):
            raise ValueError(f'Invalid ws_robot_joints_unit={self.ws_robot_joints_unit!r}')
        if self.ws_app_heartbeat_s < 1.0:
            raise ValueError('ws_app_heartbeat_s must be >= 1.0 s')

        if self.robot_mode not in VALID_ROBOT_MODES:
            raise ValueError(f'Invalid robot_mode={self.robot_mode!r}; allowed: {VALID_ROBOT_MODES}')
        if self.execution_mode not in VALID_EXECUTION_MODES:
            raise ValueError(
                f'Invalid execution_mode={self.execution_mode!r}; allowed: {VALID_EXECUTION_MODES}. '
                'Physical suture execution is strictly prohibited on the 3-DOF robot.'
            )
        if self.robot_mode in ('physical_3dof', 'physical_4dof') and self.execution_mode != 'disabled':
            raise ValueError(
                f'Safety violation: execution_mode MUST remain "disabled" when robot_mode == "{self.robot_mode}".'
            )
        if self.stop_strategy not in VALID_STOP_STRATEGIES:
            raise ValueError(f'Invalid stop_strategy={self.stop_strategy!r}; allowed: {VALID_STOP_STRATEGIES}')
        if self.rest_joints_mode not in VALID_REST_JOINTS_MODES:
            raise ValueError(f'Invalid rest_joints_mode={self.rest_joints_mode!r}')
        if self.rest_joints_unit not in ('deg', 'rad'):
            raise ValueError(f'Invalid rest_joints_unit={self.rest_joints_unit!r}')
        if self.home_reference_mode not in VALID_HOME_REF_MODES:
            raise ValueError(f'Invalid home_reference_mode={self.home_reference_mode!r}')
        if not (1.0 <= self.telemetry_rate_hz <= 100.0):
            raise ValueError(f'telemetry_rate_hz must be in [1.0, 100.0], got {self.telemetry_rate_hz}')
        if not (1 <= self.jetson_api_port <= 65535):
            raise ValueError(f'jetson_api_port out of range: {self.jetson_api_port}')
        if len(self.dashboard_joint_order) != 6:
            raise ValueError('dashboard_joint_order must contain exactly 6 joint names')
        if len(self.inactive_joints_deg) != 3:
            raise ValueError('inactive_joints_deg must contain exactly 3 values for J4, J5, J6')
        if len(self.dashboard_joint_directions) != 6 or len(self.dashboard_joint_offsets_deg) != 6:
            raise ValueError('dashboard_joint_directions and offsets must have length 6')
        if not (0.0 <= self.neutral_gripper_value <= 1.0):
            raise ValueError('neutral_gripper_value must be within [0.0, 1.0]')
        if not (0.0 <= self.neutral_suture_progress <= 9.0):
            raise ValueError('neutral_suture_progress must be within [0.0, 9.0]')

    @classmethod
    def from_params_and_env(
        cls,
        params: Optional[Mapping[str, Any]] = None,
        env: Optional[Mapping[str, str]] = None,
    ) -> 'BridgeConfig':
        """Build BridgeConfig with precedence: Environment Variables > ROS 2 Parameters > Defaults."""
        p: Dict[str, Any] = dict(params or {})
        e: Mapping[str, str] = os.environ if env is None else env

        base_url = (e.get('DASHBOARD_BASE_URL') or str(p.get('dashboard_base_url', cls.dashboard_base_url))).rstrip('/')
        ws_env = e.get('DASHBOARD_WS_URL', '').strip()
        if ws_env:
            ws_url = ws_env
        elif e.get('DASHBOARD_BASE_URL'):
            ws_url = derive_ws_url(base_url)
        else:
            ws_url = str(p.get('dashboard_ws_url', derive_ws_url(base_url)))

        robot_ws_env = e.get('DASHBOARD_ROBOT_WS_URL', '').strip()
        robot_ws_param = str(p.get('dashboard_robot_ws_url', '')).strip()
        robot_ws_url = robot_ws_env or robot_ws_param

        ws_transport = e.get(
            'DASHBOARD_WS_TRANSPORT', str(p.get('ws_transport', cls.ws_transport))
        ).strip().lower()

        cfg = cls(
            dashboard_base_url=base_url,
            dashboard_ws_url=ws_url,
            dashboard_robot_ws_url=robot_ws_url,
            ws_transport=ws_transport,
            ws_robot_joints_unit=e.get(
                'WS_ROBOT_JOINTS_UNIT', str(p.get('ws_robot_joints_unit', cls.ws_robot_joints_unit))
            ).strip().lower(),
            ws_app_heartbeat_s=_parse_float(
                e.get('WS_APP_HEARTBEAT_S', p.get('ws_app_heartbeat_s')), cls.ws_app_heartbeat_s
            ),
            ws_camera_max_bytes=_parse_int(
                e.get('WS_CAMERA_MAX_BYTES', p.get('ws_camera_max_bytes')), cls.ws_camera_max_bytes
            ),
            enable_twin_pose_v2=_parse_bool(
                e.get('ENABLE_TWIN_POSE_V2', p.get('enable_twin_pose_v2')), cls.enable_twin_pose_v2
            ),
            dashboard_api_token=e.get('DASHBOARD_API_TOKEN', str(p.get('dashboard_api_token', ''))).strip(),
            jetson_api_host=e.get('JETSON_API_HOST', str(p.get('jetson_api_host', cls.jetson_api_host))).strip(),
            jetson_api_port=_parse_int(e.get('JETSON_API_PORT', p.get('jetson_api_port')), cls.jetson_api_port),
            jetson_api_token=e.get('JETSON_API_TOKEN', str(p.get('jetson_api_token', ''))).strip(),
            enable_command_server=_parse_bool(
                e.get('ENABLE_COMMAND_SERVER', p.get('enable_command_server')), cls.enable_command_server
            ),
            require_api_auth=_parse_bool(
                e.get('REQUIRE_API_AUTH', p.get('require_api_auth')), cls.require_api_auth
            ),
            require_tailscale_source=_parse_bool(
                e.get('REQUIRE_TAILSCALE_SOURCE', p.get('require_tailscale_source')),
                cls.require_tailscale_source,
            ),
            honor_snapshot_stop=_parse_bool(
                e.get('HONOR_SNAPSHOT_STOP', p.get('honor_snapshot_stop')),
                cls.honor_snapshot_stop,
            ),
            robot_mode=e.get('ROBOT_MODE', str(p.get('robot_mode', cls.robot_mode))).strip().lower(),
            execution_mode=e.get('EXECUTION_MODE', str(p.get('execution_mode', cls.execution_mode))).strip().lower(),
            stop_strategy=e.get('STOP_STRATEGY', str(p.get('stop_strategy', cls.stop_strategy))).strip().lower(),
            stop_confirm_timeout_s=_parse_float(
                e.get('STOP_CONFIRM_TIMEOUT_S', p.get('stop_confirm_timeout_s')), cls.stop_confirm_timeout_s
            ),
            stop_stationary_vel_deg_s=_parse_float(
                e.get('STOP_STATIONARY_VEL_DEG_S', p.get('stop_stationary_vel_deg_s')),
                cls.stop_stationary_vel_deg_s,
            ),
            telemetry_rate_hz=_parse_float(
                e.get('TELEMETRY_RATE_HZ', p.get('telemetry_rate_hz')), cls.telemetry_rate_hz
            ),
            telemetry_stale_timeout_s=_parse_float(
                e.get('TELEMETRY_STALE_TIMEOUT_S', p.get('telemetry_stale_timeout_s')),
                cls.telemetry_stale_timeout_s,
            ),
            ws_connect_timeout_s=_parse_float(
                e.get('WS_CONNECT_TIMEOUT_S', p.get('ws_connect_timeout_s')), cls.ws_connect_timeout_s
            ),
            ws_ping_interval_s=_parse_float(
                e.get('WS_PING_INTERVAL_S', p.get('ws_ping_interval_s')), cls.ws_ping_interval_s
            ),
            ws_ping_timeout_s=_parse_float(
                e.get('WS_PING_TIMEOUT_S', p.get('ws_ping_timeout_s')), cls.ws_ping_timeout_s
            ),
            ws_backoff_min_s=_parse_float(
                e.get('WS_BACKOFF_MIN_S', p.get('ws_backoff_min_s')), cls.ws_backoff_min_s
            ),
            ws_backoff_max_s=_parse_float(
                e.get('WS_BACKOFF_MAX_S', p.get('ws_backoff_max_s')), cls.ws_backoff_max_s
            ),
            rest_joints_mode=e.get(
                'REST_JOINTS_MODE', str(p.get('rest_joints_mode', cls.rest_joints_mode))
            ).strip().lower(),
            rest_joints_unit=e.get(
                'REST_JOINTS_UNIT', str(p.get('rest_joints_unit', cls.rest_joints_unit))
            ).strip().lower(),
            rest_joints_fallback_hz=_parse_float(
                e.get('REST_JOINTS_FALLBACK_HZ', p.get('rest_joints_fallback_hz')),
                cls.rest_joints_fallback_hz,
            ),
            rest_timeout_s=_parse_float(e.get('REST_TIMEOUT_S', p.get('rest_timeout_s')), cls.rest_timeout_s),
            rest_queue_maxsize=_parse_int(
                e.get('REST_QUEUE_MAXSIZE', p.get('rest_queue_maxsize')), cls.rest_queue_maxsize
            ),
            joint_calibration_file=e.get(
                'JOINT_CALIBRATION_FILE', str(p.get('joint_calibration_file', ''))
            ).strip(),
            home_reference_mode=e.get(
                'HOME_REFERENCE_MODE', str(p.get('home_reference_mode', cls.home_reference_mode))
            ).strip().lower(),
            dashboard_joint_order=_parse_str_list(
                e.get('DASHBOARD_JOINT_ORDER', p.get('dashboard_joint_order')), 6, DEFAULT_JOINT_ORDER
            ),
            inactive_joints_deg=_parse_float_list(
                e.get('INACTIVE_JOINTS_DEG', p.get('inactive_joints_deg')), 3, [0.0, 0.0, 0.0]
            ),
            dashboard_joint_directions=_parse_float_list(
                e.get('DASHBOARD_JOINT_DIRECTIONS', p.get('dashboard_joint_directions')),
                6,
                [1.0, 1.0, 1.0, 1.0, 1.0, 1.0],
            ),
            dashboard_joint_offsets_deg=_parse_float_list(
                e.get('DASHBOARD_JOINT_OFFSETS_DEG', p.get('dashboard_joint_offsets_deg')),
                6,
                [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            ),
            neutral_gripper_value=_parse_float(
                e.get('NEUTRAL_GRIPPER_VALUE', p.get('neutral_gripper_value')), cls.neutral_gripper_value
            ),
            neutral_suture_progress=_parse_float(
                e.get('NEUTRAL_SUTURE_PROGRESS', p.get('neutral_suture_progress')),
                cls.neutral_suture_progress,
            ),
            slave_telemetry_topic=str(p.get('slave_telemetry_topic', cls.slave_telemetry_topic)),
            slave_joint_states_topic=str(p.get('slave_joint_states_topic', cls.slave_joint_states_topic)),
            sim_joint_states_topic=str(p.get('sim_joint_states_topic', cls.sim_joint_states_topic)),
            safety_state_topic=str(p.get('safety_state_topic', cls.safety_state_topic)),
            safety_detail_topic=str(p.get('safety_detail_topic', cls.safety_detail_topic)),
            slave_status_topic=str(p.get('slave_status_topic', cls.slave_status_topic)),
            master_status_topic=str(p.get('master_status_topic', cls.master_status_topic)),
            slave_fault_events_topic=str(p.get('slave_fault_events_topic', cls.slave_fault_events_topic)),
            mapping_diagnostics_topic=str(p.get('mapping_diagnostics_topic', cls.mapping_diagnostics_topic)),
            mission_status_topic=str(p.get('mission_status_topic', cls.mission_status_topic)),
            collision_alarm_topic=str(p.get('collision_alarm_topic', cls.collision_alarm_topic)),
            enable_vision_ingest=_parse_bool(
                e.get('ENABLE_VISION_INGEST', p.get('enable_vision_ingest')), cls.enable_vision_ingest
            ),
            vision_observation_topic=str(p.get('vision_observation_topic', cls.vision_observation_topic)),
            enable_camera_ingest=_parse_bool(
                e.get('ENABLE_CAMERA_INGEST', p.get('enable_camera_ingest')), cls.enable_camera_ingest
            ),
            camera_rgb_topic=str(p.get('camera_rgb_topic', cls.camera_rgb_topic)),
            camera_edges_topic=str(p.get('camera_edges_topic', cls.camera_edges_topic)),
            camera_mask_topic=str(p.get('camera_mask_topic', cls.camera_mask_topic)),
            camera_source=e.get('CAMERA_SOURCE', str(p.get('camera_source', cls.camera_source))).strip(),
            camera_calibration_id=e.get(
                'CAMERA_CALIBRATION_ID', str(p.get('camera_calibration_id', cls.camera_calibration_id))
            ).strip(),
            camera_calibration_state=e.get(
                'CAMERA_CALIBRATION_STATE', str(p.get('camera_calibration_state', cls.camera_calibration_state))
            ).strip(),
            camera_rate_hz=_parse_float(e.get('CAMERA_RATE_HZ', p.get('camera_rate_hz')), cls.camera_rate_hz),
            camera_jpeg_quality=_parse_int(
                e.get('CAMERA_JPEG_QUALITY', p.get('camera_jpeg_quality')), cls.camera_jpeg_quality
            ),
            enable_incident_ingest=_parse_bool(
                e.get('ENABLE_INCIDENT_INGEST', p.get('enable_incident_ingest')), cls.enable_incident_ingest
            ),
            incident_cooldown_s=_parse_float(
                e.get('INCIDENT_COOLDOWN_S', p.get('incident_cooldown_s')), cls.incident_cooldown_s
            ),
            report_saturation_incidents=_parse_bool(
                e.get('REPORT_SATURATION_INCIDENTS', p.get('report_saturation_incidents')),
                cls.report_saturation_incidents,
            ),
        )
        cfg.validate()
        return cfg
