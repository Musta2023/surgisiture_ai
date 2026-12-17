"""JSON schema contract & BridgeConfig validation tests."""

import math
import pytest
from pydantic import ValidationError

from surgisuture_dashboard_bridge.config import BridgeConfig
from surgisuture_dashboard_bridge.schemas import (
    CameraIngestPayload,
    ExecuteStitchRequest,
    ExecuteStitchResponse,
    IncidentIngestPayload,
    RestJointsIngestPayload,
    StopRequest,
    StopResponse,
    SurgiSnapshotSummary,
    TwinPoseMessage,
    VisionAIIngestPayload,
)


def test_twin_pose_exact_contract() -> None:
    raw = {
        'type': 'twin_pose',
        'payload': {
            'joints_deg': [-12.4, 28.5, 64.2, 10.0, 45.0, -18.0],
            'gripper': 0.42,
            'suture_progress': 3.0,
        },
    }
    msg = TwinPoseMessage.model_validate(raw)
    assert msg.type == 'twin_pose'
    assert msg.payload.joints_deg == [-12.4, 28.5, 64.2, 10.0, 45.0, -18.0]
    assert msg.payload.gripper == 0.42
    assert msg.payload.suture_progress == 3.0


def test_twin_pose_rejects_nan_and_wrong_length() -> None:
    with pytest.raises(ValidationError):
        TwinPoseMessage.model_validate({
            'type': 'twin_pose',
            'payload': {
                'joints_deg': [0.0, math.nan, 0.0, 0.0, 0.0, 0.0],
                'gripper': 0.0,
                'suture_progress': 0.0,
            },
        })
    with pytest.raises(ValidationError):
        TwinPoseMessage.model_validate({
            'type': 'twin_pose',
            'payload': {
                'joints_deg': [0.0, 0.0, 0.0],
                'gripper': 0.0,
                'suture_progress': 0.0,
            },
        })
    with pytest.raises(ValidationError):
        TwinPoseMessage.model_validate({
            'type': 'twin_pose',
            'payload': {
                'joints_deg': [0.0] * 6,
                'gripper': 1.5,
                'suture_progress': 0.0,
            },
        })


def test_surgi_snapshot_extraction_ignores_extra_fields() -> None:
    raw_snapshot = {
        'twin': {
            'joints_deg': [1.0, 2.0, 3.0, 0.0, 0.0, 0.0],
            'gripper': 0.0,
            'suture_progress': 0.0,
            'extra_ui_color': '#00ff00',
        },
        'auth': {'decision': 'pending', 'operator': 'dr_x'},
        'stop': {'requested_at': '2026-12-15T12:00:00Z'},
        'execution': {'stitch_id': 2, 'stage': 'idle'},
        'unrecognized_section': {'foo': 'bar'},
    }
    summary = SurgiSnapshotSummary.from_raw_snapshot(raw_snapshot)
    assert summary.twin_joints_deg == [1.0, 2.0, 3.0, 0.0, 0.0, 0.0]
    assert summary.auth_decision == 'pending'
    assert summary.stop_requested_at == '2026-12-15T12:00:00Z'
    assert summary.execution_stitch_id == 2


def test_rest_joints_exact_contract() -> None:
    raw = {
        'position': [-12.4, 28.5, 64.2, 10.0, 45.0, -18.0],
        'unit': 'deg',
        'gripper': 0.42,
        'suture_progress': 3.0,
        'arm_state_label': 'Commissioning 3-DOF — Désarmé',
        'stamp': '2026-12-14T12:15:00Z',
    }
    p = RestJointsIngestPayload.model_validate(raw)
    assert p.unit == 'deg'
    assert len(p.position) == 6

    with pytest.raises(ValidationError):
        RestJointsIngestPayload.model_validate({**raw, 'unit': 'turns'})


def test_vision_ai_exact_contract() -> None:
    raw = {
        'obs_key': 'obs-20261214-01',
        'model': 'U-Net++',
        'confidence': 0.94,
        'inference_ms': 28.5,
        'valid': True,
        'reject_reasons': [],
        'px_to_mm': 0.125,
        'pairs': [
            {
                'stitch_id': 1,
                'E': {'x': 234, 'y': 146},
                'X': {'x': 234, 'y': 178},
                'frame': 'support',
                'target_support_m': {'x': 0.21, 'y': 0.18, 'z': 0.02},
                'visible': True,
                'calibrated': True,
                'accessible': True,
                'spacing_error_mm': 0.4,
                'margin_to_edge_mm': 2.1,
                'in_sutured_zone': False,
                'admissible': True,
            }
        ],
    }
    p = VisionAIIngestPayload.model_validate(raw)
    assert p.pairs[0].E.x == 234
    assert p.pairs[0].target_support_m.z == 0.02


def test_camera_and_incident_and_command_contracts() -> None:
    cam = CameraIngestPayload.model_validate({
        'source': 'rgb',
        'image_ref': 'frame-rgb-0042',
        'calibration_id': 'calib-macro-v21',
        'calibration_state': 'Validée',
        'fps': 30.0,
        'resolution': {'w': 640, 'h': 480},
        'rgb_data_url': 'data:image/jpeg;base64,/9j/4AAQ',
        'edges_data_url': 'data:image/png;base64,iVBOR',
        'mask_data_url': 'data:image/png;base64,iVBOR',
    })
    assert cam.resolution.w == 640

    inc = IncidentIngestPayload.model_validate({
        'type': 'delai_depasse',
        'gravite': 'critique',
        'motif': '[WATCHDOG] Expiration watchdog ESP32',
        'action_conseillee': 'Vérifier liaison USB',
        'stitch_id': 1,
    })
    assert inc.gravite == 'critique'

    # Reject non-OpenAPI incident types/severities and zero fps (exclusiveMinimum: 0.0)
    with pytest.raises(ValidationError):
        IncidentIngestPayload.model_validate({
            'type': 'servo_tracking_fault',
            'gravite': 'elevee',
            'motif': 'invalid enum test',
        })
    with pytest.raises(ValidationError):
        CameraIngestPayload.model_validate({
            'source': 'rgb',
            'fps': 0.0,
            'resolution': {'w': 640, 'h': 480},
            'rgb_data_url': 'data:image/jpeg;base64,/9j/4AAQ',
        })
    cam_first_frame = CameraIngestPayload.model_validate({
        'source': 'rgb',
        'fps': None,
        'resolution': {'w': 640, 'h': 480},
        'rgb_data_url': 'data:image/jpeg;base64,/9j/4AAQ',
    })
    assert cam_first_frame.fps is None

    ex_req = ExecuteStitchRequest.model_validate({
        'run_id': 'run-20261214111553-rss8',
        'stitch_id': 1,
        'entry': {'x_m': 0.21, 'y_m': 0.18, 'z_m': 0.02},
        'exit': {'x_m': 0.25, 'y_m': 0.18, 'z_m': 0.02},
    })
    assert ex_req.entry.x_m == 0.21

    ex_resp = ExecuteStitchResponse.model_validate({
        'ok': True,
        'run_id': 'run-20261214111553-rss8',
        'stitch_id': 1,
        'statut': 'termine',
        'collision': False,
        'arret_confirme': True,
        'erreur_cible_mm': 0.25,
        'erreur_passage_mm': 0.19,
        'duree_s': 4.2,
        'opening_before_mm': 3.8,
    })
    assert ex_resp.arret_confirme is True

    stop_req = StopRequest.model_validate({'reason': "Arrêt demandé par l'opérateur"})
    stop_resp = StopResponse.model_validate({'ok': True, 'arret_confirme': True})
    assert stop_req.reason.startswith('Arrêt')
    assert stop_resp.ok is True


def test_bridge_config_safety_invariants_and_env_overrides() -> None:
    cfg = BridgeConfig.from_params_and_env(
        params={'dashboard_base_url': 'http://old:8000'},
        env={
            'DASHBOARD_BASE_URL': 'https://surgisuture-dashboard.tail123.ts.net:8443',
            'TELEMETRY_RATE_HZ': '20',
            'JETSON_API_PORT': '8080',
        },
    )
    assert cfg.dashboard_ws_url == 'wss://surgisuture-dashboard.tail123.ts.net:8443/ws/twin'
    assert cfg.jetson_api_port == 8080
    assert cfg.execution_mode == 'disabled'

    # Physical 3-DOF mode MUST reject execution_mode='simulation' or 'physical'
    with pytest.raises(ValueError):
        BridgeConfig.from_params_and_env(
            env={'ROBOT_MODE': 'physical_3dof', 'EXECUTION_MODE': 'simulation'}
        )
    with pytest.raises(ValueError):
        BridgeConfig.from_params_and_env(
            env={'ROBOT_MODE': 'physical_3dof', 'EXECUTION_MODE': 'physical'}
        )
    # Physical 4-DOF mode also MUST forbid execution until validated & keep twin_pose_v2 disabled by default
    cfg4 = BridgeConfig.from_params_and_env(env={'ROBOT_MODE': 'physical_4dof'})
    assert cfg4.execution_mode == 'disabled'
    assert cfg4.enable_twin_pose_v2 is False
    with pytest.raises(ValueError):
        BridgeConfig.from_params_and_env(
            env={'ROBOT_MODE': 'physical_4dof', 'EXECUTION_MODE': 'simulation'}
        )


def test_twin_pose_v2_native_4dof_schema() -> None:
    from surgisuture_dashboard_bridge.schemas import TwinPoseV2Message, TwinPoseV2Payload

    msg = TwinPoseV2Message(
        payload=TwinPoseV2Payload(
            joints_deg=[10.0, 5.0, -8.0, 25.0],
            gripper=0.0,
            gripper_source='unavailable',
            suture_progress=0.0,
        )
    )
    dumped = msg.model_dump()
    assert dumped['type'] == 'twin_pose_v2'
    assert dumped['payload']['robot_model'] == 'surgisuture_4dof'
    assert dumped['payload']['arm_dof'] == 4
    assert dumped['payload']['joint_names'] == ['J1', 'J2', 'J3', 'J6']
    assert dumped['payload']['joints_deg'] == [10.0, 5.0, -8.0, 25.0]

    # Reject wrong joint naming (e.g. renaming J6 to J4!)
    with pytest.raises(ValidationError):
        TwinPoseV2Payload(
            joint_names=['J1', 'J2', 'J3', 'J4'],
            joints_deg=[0.0, 0.0, 0.0, 0.0],
            gripper=0.0,
            suture_progress=0.0,
        )
    # Reject 6-element vector in v2
    with pytest.raises(ValidationError):
        TwinPoseV2Payload(
            joints_deg=[0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            gripper=0.0,
            suture_progress=0.0,
        )

