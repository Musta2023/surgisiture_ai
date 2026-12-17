"""Exact Pydantic v2 JSON contract schemas matching the existing remote FastAPI Dashboard.

Contracts covered:
  - WebSocket /ws/twin outbound: TwinPoseMessage (type="twin_pose")
  - WebSocket /ws/twin inbound:  SurgiSnapshot (safe non-blocking summary extractor)
  - REST POST /api/ingest/joints: RestJointsIngestPayload
  - REST POST /api/ingest/ai:     VisionAIIngestPayload
  - REST POST /api/ingest/camera: CameraIngestPayload
  - REST POST /api/ingest/incident: IncidentIngestPayload
  - Jetson POST /execute_stitch:  ExecuteStitchRequest & ExecuteStitchResponse
  - Jetson POST /stop:            StopRequest & StopResponse

Never invent incompatible field names or silently allow NaN/Inf values onto the wire.
"""

from __future__ import annotations

from datetime import datetime, timezone
import math
from typing import Any, Dict, List, Literal, Optional, Union

from pydantic import BaseModel, ConfigDict, Field, field_validator


def utc_now_iso() -> str:
    """Return actual UTC timestamp in ISO-8601 format with trailing Z."""
    return datetime.now(timezone.utc).strftime('%Y-%m-%dT%H:%M:%SZ')


def _ensure_finite_float_list(values: List[float], expected_len: int, field_name: str) -> List[float]:
    if len(values) != expected_len:
        raise ValueError(f'{field_name} must contain exactly {expected_len} elements, got {len(values)}')
    out: List[float] = []
    for idx, val in enumerate(values):
        fval = float(val)
        if not math.isfinite(fval):
            raise ValueError(f'{field_name}[{idx}] must be finite, got {val!r}')
        out.append(round(fval, 4))
    return out


def _ensure_finite(val: float, field_name: str) -> float:
    fval = float(val)
    if not math.isfinite(fval):
        raise ValueError(f'{field_name} must be finite, got {val!r}')
    return fval


# =============================================================================
# 1. WebSocket /ws/twin — Outbound Twin Pose & Inbound SurgiSnapshot
# =============================================================================

class TwinPosePayload(BaseModel):
    """Exact payload inside WS /ws/twin twin_pose message."""

    model_config = ConfigDict(extra='forbid')

    joints_deg: List[float] = Field(..., min_length=6, max_length=6)
    gripper: float = Field(..., ge=0.0, le=1.0)
    suture_progress: float = Field(..., ge=0.0, le=9.0)

    @field_validator('joints_deg')
    @classmethod
    def _validate_joints(cls, v: List[float]) -> List[float]:
        return _ensure_finite_float_list(v, 6, 'joints_deg')

    @field_validator('gripper', 'suture_progress')
    @classmethod
    def _validate_scalars(cls, v: float, info) -> float:
        return round(_ensure_finite(v, info.field_name), 4)


class TwinPoseMessage(BaseModel):
    """Exact WS message sent by Jetson client to ws://<DASHBOARD_HOST>:8000/ws/twin."""

    model_config = ConfigDict(extra='forbid')

    type: Literal['twin_pose'] = 'twin_pose'
    payload: TwinPosePayload


CANONICAL_4DOF_V2_NAMES: List[str] = ['J1', 'J2', 'J3', 'J6']


class TwinPoseV2Payload(BaseModel):
    """Proposed versioned native 4-DOF Digital Twin payload (gated behind enable_twin_pose_v2=False).

    Retains original identifiers ['J1', 'J2', 'J3', 'J6'] (J4 & J5 permanently removed).
    Do NOT transmit on live wire until the remote Dashboard backend confirms twin_pose_v2 support.
    """

    model_config = ConfigDict(extra='forbid')

    robot_model: Literal['surgisuture_4dof'] = 'surgisuture_4dof'
    arm_dof: Literal[4] = 4
    joint_names: List[str] = Field(
        default_factory=lambda: list(CANONICAL_4DOF_V2_NAMES), min_length=4, max_length=4
    )
    joints_deg: List[float] = Field(..., min_length=4, max_length=4)
    feedback_source: Literal[
        'servo_shaft_derived',
        'physical_urdf_joint_state',
        'simulation_joint_state',
    ] = 'servo_shaft_derived'
    gripper: float = Field(..., ge=0.0, le=1.0)
    gripper_source: Literal['unavailable', 'commanded', 'estimated', 'simulation'] = 'unavailable'
    suture_progress: float = Field(..., ge=0.0, le=9.0)

    @field_validator('joint_names')
    @classmethod
    def _validate_joint_names(cls, v: List[str]) -> List[str]:
        if list(v) != CANONICAL_4DOF_V2_NAMES:
            raise ValueError(
                f'joint_names must match canonical 4-DOF ordering {CANONICAL_4DOF_V2_NAMES}, got {v!r}'
            )
        return list(v)

    @field_validator('joints_deg')
    @classmethod
    def _validate_joints_4dof(cls, v: List[float]) -> List[float]:
        return _ensure_finite_float_list(v, 4, 'joints_deg')

    @field_validator('gripper', 'suture_progress')
    @classmethod
    def _validate_scalars_v2(cls, v: float, info) -> float:
        return round(_ensure_finite(v, info.field_name), 4)


class TwinPoseV2Message(BaseModel):
    """Proposed versioned native 4-DOF WebSocket message (disabled by default until Dashboard confirms)."""

    model_config = ConfigDict(extra='forbid')

    type: Literal['twin_pose_v2'] = 'twin_pose_v2'
    payload: TwinPoseV2Payload


class SurgiSnapshotSummary(BaseModel):
    """Extracted supported fields from inbound Dashboard SurgiSnapshot messages.

    Unknown/extra fields on the Dashboard snapshot are ignored gracefully so
    future Dashboard UI extensions never break telemetry reception.
    """

    model_config = ConfigDict(extra='ignore')

    twin_joints_deg: Optional[List[float]] = None
    twin_gripper: Optional[float] = None
    twin_suture_progress: Optional[float] = None
    auth_decision: Optional[str] = None
    stop_requested_at: Optional[str] = None
    execution_stitch_id: Optional[int] = None
    received_at_utc: str = Field(default_factory=utc_now_iso)

    @classmethod
    def from_raw_snapshot(cls, raw: Dict[str, Any]) -> 'SurgiSnapshotSummary':
        """Safely extract supported nested fields from a Dashboard SurgiSnapshot dict."""
        # Support either top-level snapshot or wrapped {"type": "snapshot", "payload": {...}}
        data = raw.get('payload') if isinstance(raw.get('payload'), dict) and 'twin' not in raw else raw
        if not isinstance(data, dict):
            data = {}

        twin = data.get('twin') if isinstance(data.get('twin'), dict) else {}
        auth = data.get('auth') if isinstance(data.get('auth'), dict) else {}
        stop = data.get('stop') if isinstance(data.get('stop'), dict) else {}
        execution = data.get('execution') if isinstance(data.get('execution'), dict) else {}

        joints_raw = twin.get('joints_deg')
        joints_deg: Optional[List[float]] = None
        if isinstance(joints_raw, list) and len(joints_raw) == 6:
            try:
                joints_deg = [float(x) for x in joints_raw]
            except (TypeError, ValueError):
                joints_deg = None

        def _opt_float(val: Any) -> Optional[float]:
            if val is None:
                return None
            try:
                f = float(val)
                return f if math.isfinite(f) else None
            except (TypeError, ValueError):
                return None

        def _opt_int(val: Any) -> Optional[int]:
            if val is None:
                return None
            try:
                return int(val)
            except (TypeError, ValueError):
                return None

        auth_dec = auth.get('decision')
        stop_req = stop.get('requested_at')
        return cls(
            twin_joints_deg=joints_deg,
            twin_gripper=_opt_float(twin.get('gripper')),
            twin_suture_progress=_opt_float(twin.get('suture_progress')),
            auth_decision=str(auth_dec) if auth_dec is not None else None,
            stop_requested_at=str(stop_req) if stop_req is not None else None,
            execution_stitch_id=_opt_int(execution.get('stitch_id')),
        )


# =============================================================================
# 2. REST POST /api/ingest/joints
# =============================================================================

class RestJointsIngestPayload(BaseModel):
    """Exact JSON contract for POST /api/ingest/joints."""

    model_config = ConfigDict(extra='forbid')

    position: List[float] = Field(..., min_length=6, max_length=6)
    unit: Literal['deg', 'rad'] = 'deg'
    gripper: float = Field(..., ge=0.0, le=1.0)
    suture_progress: float = Field(..., ge=0.0, le=9.0)
    arm_state_label: str = Field(..., min_length=1)
    stamp: str = Field(default_factory=utc_now_iso)

    @field_validator('position')
    @classmethod
    def _validate_position(cls, v: List[float]) -> List[float]:
        return _ensure_finite_float_list(v, 6, 'position')

    @field_validator('gripper', 'suture_progress')
    @classmethod
    def _validate_scalars(cls, v: float, info) -> float:
        return round(_ensure_finite(v, info.field_name), 4)

    @field_validator('stamp')
    @classmethod
    def _validate_stamp(cls, v: str) -> str:
        # Must parse as ISO-8601 timestamp
        datetime.fromisoformat(v.replace('Z', '+00:00'))
        return v


# =============================================================================
# 3. REST POST /api/ingest/ai (WF01 / WF02)
# =============================================================================

class PixelPoint2D(BaseModel):
    model_config = ConfigDict(extra='forbid')
    x: float
    y: float

    @field_validator('x', 'y')
    @classmethod
    def _finite(cls, v: float, info) -> float:
        return _ensure_finite(v, info.field_name)


class MetricPoint3D(BaseModel):
    model_config = ConfigDict(extra='forbid')
    x: float
    y: float
    z: float

    @field_validator('x', 'y', 'z')
    @classmethod
    def _finite(cls, v: float, info) -> float:
        return _ensure_finite(v, info.field_name)


class SuturePairObservation(BaseModel):
    model_config = ConfigDict(extra='forbid')

    stitch_id: int = Field(..., ge=1)
    E: PixelPoint2D
    X: PixelPoint2D
    frame: Optional[Literal['support', 'optique']] = None
    target_support_m: Optional[MetricPoint3D] = None
    visible: Optional[bool] = None
    calibrated: Optional[bool] = None
    accessible: Optional[bool] = None
    spacing_error_mm: Optional[float] = Field(default=None, ge=0.0)
    margin_to_edge_mm: Optional[float] = None
    in_sutured_zone: Optional[bool] = None
    admissible: Optional[bool] = None
    reject_reason: Optional[str] = None

    @field_validator('spacing_error_mm', 'margin_to_edge_mm')
    @classmethod
    def _finite(cls, v: Optional[float], info) -> Optional[float]:
        if v is None:
            return None
        return _ensure_finite(v, info.field_name)


class VisionAIIngestPayload(BaseModel):
    """Exact JSON contract for POST /api/ingest/ai and /ws/robot type='ai'.

    Verified against live Dashboard OpenAPI v0.2.0 `MustaphaAiPayload`.
    """

    model_config = ConfigDict(extra='forbid')

    obs_key: str = Field(..., min_length=1)
    model: str = Field(..., min_length=1)
    confidence: Optional[float] = Field(default=None, ge=0.0, le=1.0)
    inference_ms: Optional[float] = Field(default=None, ge=0.0)
    valid: bool
    reject_reasons: List[str] = Field(default_factory=list)
    px_to_mm: Optional[float] = Field(default=None, gt=0.0)
    pairs: List[SuturePairObservation] = Field(default_factory=list)

    @field_validator('confidence')
    @classmethod
    def _finite_opt_conf(cls, v: Optional[float]) -> Optional[float]:
        if v is None:
            return None
        return _ensure_finite(v, 'confidence')

    @field_validator('inference_ms', 'px_to_mm')
    @classmethod
    def _finite(cls, v: Optional[float], info) -> Optional[float]:
        if v is None:
            return None
        return _ensure_finite(v, info.field_name)


# =============================================================================
# 4. REST POST /api/ingest/camera
# =============================================================================

CAMERA_SOURCES = Literal['simulation', 'usb_pc', 'rgb', 'rgbd', 'blender']


class CameraResolution(BaseModel):
    model_config = ConfigDict(extra='forbid')
    w: int = Field(..., gt=0)
    h: int = Field(..., gt=0)


class CameraIngestPayload(BaseModel):
    """Exact JSON contract for POST /api/ingest/camera and /ws/robot type='camera'.

    Verified against live Dashboard OpenAPI v0.2.0 `CameraFramePayload`:
      - `source` enum: simulation | usb_pc | rgb | rgbd | blender
      - `fps` must be strictly > 0.0 or None (never 0.0).
    """

    model_config = ConfigDict(extra='forbid')

    source: CAMERA_SOURCES = 'rgb'
    image_ref: Optional[str] = Field(default=None, min_length=1)
    calibration_id: Optional[str] = Field(default=None, min_length=1)
    calibration_state: Optional[str] = Field(default=None, min_length=1)
    fps: Optional[float] = Field(default=None, gt=0.0)
    resolution: CameraResolution
    rgb_data_url: str = Field(..., min_length=1)
    edges_data_url: Optional[str] = None
    mask_data_url: Optional[str] = None

    @field_validator('fps')
    @classmethod
    def _finite_fps(cls, v: Optional[float]) -> Optional[float]:
        if v is None:
            return None
        return round(_ensure_finite(v, 'fps'), 2)

    @field_validator('rgb_data_url')
    @classmethod
    def _validate_rgb_url(cls, v: str) -> str:
        if not v.startswith('data:image/'):
            raise ValueError('rgb_data_url must be a valid data:image/... base64 URL')
        return v

    @field_validator('edges_data_url', 'mask_data_url')
    @classmethod
    def _validate_opt_url(cls, v: Optional[str]) -> Optional[str]:
        if v is not None and v != '' and not v.startswith('data:image/'):
            raise ValueError('Optional image data URL must start with data:image/')
        return v


# =============================================================================
# 5. REST POST /api/ingest/incident
# =============================================================================

INCIDENT_TYPES = Literal[
    'perception',
    'cible',
    'refus_operateur',
    'delai_depasse',
    'annulation',
    'collision',
    'arret_non_confirme',
    'erreur',
    'echec',
    'statut_inconnu',
]
INCIDENT_SEVERITIES = Literal['avertissement', 'critique']


class IncidentIngestPayload(BaseModel):
    """Exact JSON contract for POST /api/ingest/incident and /ws/robot type='incident'.

    Verified against live Dashboard OpenAPI v0.2.0 `IncidentPayload`.
    """

    model_config = ConfigDict(extra='forbid')

    type: INCIDENT_TYPES
    gravite: Optional[INCIDENT_SEVERITIES] = None
    motif: str = Field(..., min_length=1)
    action_conseillee: Optional[str] = Field(default=None, min_length=1)
    stitch_id: Optional[int] = Field(default=None, ge=1)


# =============================================================================
# 6. Jetson Command Server: POST /execute_stitch & POST /stop
# =============================================================================

class StitchPoint3DM(BaseModel):
    model_config = ConfigDict(extra='forbid')

    x_m: float
    y_m: float
    z_m: float

    @field_validator('x_m', 'y_m', 'z_m')
    @classmethod
    def _finite(cls, v: float, info) -> float:
        return _ensure_finite(v, info.field_name)


class ExecuteStitchRequest(BaseModel):
    """Exact request schema expected from Dashboard on POST /execute_stitch."""

    model_config = ConfigDict(extra='forbid')

    run_id: str = Field(..., min_length=1)
    stitch_id: int = Field(..., ge=1)
    entry: StitchPoint3DM
    exit: StitchPoint3DM


class ExecuteStitchResponse(BaseModel):
    """Exact response schema returned by Jetson on POST /execute_stitch.

    Measurement fields are None when execution was rejected or aborted so
    unmeasured metrics are never fabricated.
    """

    model_config = ConfigDict(extra='forbid')

    ok: bool
    run_id: str
    stitch_id: int
    statut: str
    collision: bool
    arret_confirme: bool
    erreur_cible_mm: Optional[float] = None
    erreur_passage_mm: Optional[float] = None
    duree_s: Optional[float] = None
    opening_before_mm: Optional[float] = None


class StopRequest(BaseModel):
    """Exact request schema expected from Dashboard on POST /stop."""

    model_config = ConfigDict(extra='forbid')

    reason: str = Field(..., min_length=1)


class StopResponse(BaseModel):
    """Exact response schema returned by Jetson on POST /stop."""

    model_config = ConfigDict(extra='forbid')

    ok: bool
    arret_confirme: bool


# =============================================================================
# 7. Latest Bidirectional WebSocket Protocol: /ws/robot
#    Envelope: {"type": "<message_type>", "payload": {...}}
#    Outgoing: joints, ai, camera, incident, ping, stitch_done, stop_confirmed
#    Incoming: welcome, ack, pong, execute_stitch, emergency_stop
# =============================================================================

class RobotJointsPayload(BaseModel):
    """Exact `joints` payload over /ws/robot."""

    model_config = ConfigDict(extra='forbid')

    position: List[float] = Field(..., min_length=6, max_length=6)
    unit: Literal['rad', 'deg'] = 'rad'
    gripper: float = Field(..., ge=0.0, le=1.0)

    @field_validator('position')
    @classmethod
    def _validate_position(cls, v: List[float]) -> List[float]:
        return _ensure_finite_float_list(v, 6, 'position')

    @field_validator('gripper')
    @classmethod
    def _validate_gripper(cls, v: float) -> float:
        return round(_ensure_finite(v, 'gripper'), 4)


class RobotJointsMessage(BaseModel):
    model_config = ConfigDict(extra='forbid')
    type: Literal['joints'] = 'joints'
    payload: RobotJointsPayload


class RobotAIUnavailablePayload(BaseModel):
    """Honest invalid/unavailable Vision AI observation payload (never fabricates fields)."""

    model_config = ConfigDict(extra='forbid')

    obs_key: str = Field(..., min_length=1)
    valid: Literal[False] = False
    pairs: List[SuturePairObservation] = Field(default_factory=list)
    reject_reasons: List[str] = Field(default_factory=list)


class RobotAIMessage(BaseModel):
    model_config = ConfigDict(extra='forbid')
    type: Literal['ai'] = 'ai'
    payload: Union[VisionAIIngestPayload, RobotAIUnavailablePayload]


class RobotCameraMessage(BaseModel):
    model_config = ConfigDict(extra='forbid')
    type: Literal['camera'] = 'camera'
    payload: CameraIngestPayload


class RobotIncidentMessage(BaseModel):
    model_config = ConfigDict(extra='forbid')
    type: Literal['incident'] = 'incident'
    payload: IncidentIngestPayload


class RobotPingMessage(BaseModel):
    """Exact `/ws/robot` ping envelope per doc_mustapha_tailscale_ws.md: {"type": "ping", "payload": {}}."""

    model_config = ConfigDict(extra='forbid')
    type: Literal['ping'] = 'ping'
    payload: Dict[str, Any] = Field(default_factory=dict)


class RobotStitchDonePayload(BaseModel):
    """Exact `/ws/robot` stitch_done payload per doc_mustapha_tailscale_ws.md.

    Fields:
      - stitch_id: int
      - status: str (e.g. "termine", "refuse_commissioning_3dof", "annule", "duplique_refuse")
      - ok: bool
      - run_id: Optional[str]
      - collision: bool
      - arret_confirme: bool
      - erreur_cible_mm / erreur_passage_mm / duree_s / opening_before_mm: Optional[float] (NEVER fabricated!)
    """

    model_config = ConfigDict(extra='forbid')

    stitch_id: int = Field(..., ge=1)
    status: str = Field(..., min_length=1)
    ok: bool = False
    run_id: Optional[str] = None
    collision: bool = False
    arret_confirme: bool = False
    erreur_cible_mm: Optional[float] = None
    erreur_passage_mm: Optional[float] = None
    duree_s: Optional[float] = None
    opening_before_mm: Optional[float] = None

    @classmethod
    def from_execute_response(cls, resp: ExecuteStitchResponse) -> 'RobotStitchDonePayload':
        return cls(
            stitch_id=resp.stitch_id,
            status=resp.statut,
            ok=resp.ok,
            run_id=resp.run_id,
            collision=resp.collision,
            arret_confirme=resp.arret_confirme,
            erreur_cible_mm=resp.erreur_cible_mm,
            erreur_passage_mm=resp.erreur_passage_mm,
            duree_s=resp.duree_s,
            opening_before_mm=resp.opening_before_mm,
        )


class RobotStitchDoneMessage(BaseModel):
    model_config = ConfigDict(extra='forbid')
    type: Literal['stitch_done'] = 'stitch_done'
    payload: RobotStitchDonePayload


class RobotStopConfirmedPayload(BaseModel):
    """Exact `/ws/robot` stop_confirmed payload per doc_mustapha_tailscale_ws.md:
        {"confirmed": true, "motif": "Arrêt ROS 2 OK"}
    """

    model_config = ConfigDict(extra='forbid')

    confirmed: bool
    motif: str = Field(..., min_length=1)


class RobotStopConfirmedMessage(BaseModel):
    model_config = ConfigDict(extra='forbid')
    type: Literal['stop_confirmed'] = 'stop_confirmed'
    payload: RobotStopConfirmedPayload


class RobotIncomingEnvelope(BaseModel):
    """Flexible envelope parser for incoming /ws/robot messages.

    Handles BOTH nested `{"type": "...", "payload": {...}}` (welcome, execute_stitch,
    emergency_stop) AND flat top-level server replies per doc_mustapha_tailscale_ws.md:
      - `{"type": "pong", "ts": "..."}`
      - `{"type": "ack", "event": "joints", "ok": true}`
    """

    model_config = ConfigDict(extra='allow')

    type: str = Field(..., min_length=1)
    payload: Dict[str, Any] = Field(default_factory=dict)
    event: Optional[str] = None
    ok: Optional[bool] = None
    ts: Optional[str] = None

