"""Unit tests for edge-triggered incident reporting and non-blocking camera encoding."""

import numpy as np

from surgisuture_dashboard_bridge.camera_encoder import CameraFrameBuffer
from surgisuture_dashboard_bridge.incident_detector import IncidentDetector


def test_incident_detector_deduplicates_and_respects_cooldown() -> None:
    det = IncidentDetector(cooldown_s=10.0, report_saturation=False)

    # First occurrence at t=100 -> emits once (mapped to live OpenAPI IncidentPayload enums)
    emitted1 = det.evaluate_safety_faults(['SLAVE_TRACKING_ERR', 'SLAVE_ADC_J2'], now_mono=100.0)
    assert len(emitted1) == 2
    assert all(e.type == 'erreur' and e.gravite == 'critique' for e in emitted1)
    assert any('[TRACKING_ERR]' in e.motif for e in emitted1)
    assert any('[ADC_J2]' in e.motif for e in emitted1)

    # Same active faults at 50 Hz (t=100.02, t=100.04) -> ZERO spam!
    assert det.evaluate_safety_faults(['SLAVE_TRACKING_ERR', 'SLAVE_ADC_J2'], now_mono=100.02) == []
    assert det.evaluate_safety_faults(['SLAVE_TRACKING_ERR', 'SLAVE_ADC_J2'], now_mono=100.04) == []

    # Fault clears then re-triggers INSIDE cooldown (t=105.0) -> suppressed
    assert det.evaluate_safety_faults([], now_mono=102.0) == []
    assert det.evaluate_safety_faults(['SLAVE_TRACKING_ERR'], now_mono=105.0) == []

    # Clears and re-triggers AFTER cooldown (t=112.0) -> emits again!
    assert det.evaluate_safety_faults([], now_mono=111.0) == []
    emitted2 = det.evaluate_safety_faults(['SLAVE_TRACKING_ERR'], now_mono=112.0)
    assert len(emitted2) == 1
    assert emitted2[0].type == 'erreur'
    assert '[TRACKING_ERR]' in emitted2[0].motif


def test_incident_detector_collision_requires_rising_edge_alarm() -> None:
    det = IncidentDetector(cooldown_s=10.0)
    assert det.evaluate_collision_alarm(False, now_mono=10.0) is None
    inc = det.evaluate_collision_alarm(True, stitch_id=2, now_mono=11.0)
    assert inc is not None
    assert inc.type == 'collision'
    assert inc.gravite == 'critique'
    assert inc.stitch_id == 2
    assert 'J4' not in inc.motif  # Never fabricate J4 force sensor claims!

    # Repeated True does not spam
    assert det.evaluate_collision_alarm(True, stitch_id=2, now_mono=11.1) is None


def test_camera_frame_buffer_encodes_rgb_jpeg_and_png_masks() -> None:
    buf = CameraFrameBuffer(
        source='rgb',
        calibration_id='calib-c920-v1',
        calibration_state='Non calibrée',
        jpeg_quality=80,
    )
    rgb = np.zeros((120, 160, 3), dtype=np.uint8)
    rgb[:, :, 0] = 200  # red channel in rgb8
    mask = np.full((120, 160), 255, dtype=np.uint8)

    buf.update_rgb(160, 120, 'rgb8', 160 * 3, rgb.tobytes())
    buf.update_mask(160, 120, 'mono8', 160, mask.tobytes())

    built = buf.build_latest_payload()
    assert built is not None
    payload, nbytes, _fps = built
    assert payload.source == 'rgb'  # Honest RGB label, never 'rgbd'
    assert payload.fps is None  # First frame has no measured inter-frame FPS (never sends invalid 0.0)
    assert payload.resolution.w == 160
    assert payload.resolution.h == 120
    assert payload.rgb_data_url.startswith('data:image/jpeg;base64,')
    assert payload.mask_data_url is not None and payload.mask_data_url.startswith('data:image/png;base64,')
    assert payload.edges_data_url is None
    assert nbytes > 100

    # Calling again without a new frame returns None (no redundant upload)
    assert buf.build_latest_payload() is None
