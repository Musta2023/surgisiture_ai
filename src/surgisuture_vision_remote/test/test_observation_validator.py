"""Unit tests for ObservationValidator (stale/out-of-order rejection, Spark offline invalidation)."""

import numpy as np

from surgisuture_vision_remote.coordinate_transformer import (
    CameraCalibrationModel,
    RGBPlaneCoordinateTransformer,
    SupportPlaneGeometry,
    quaternion_translation_to_matrix,
)
from surgisuture_vision_remote.image_preprocessor import PreprocessedFrame
from surgisuture_vision_remote.inference_schemas import (
    PixelCoord,
    PixelSuturePair,
    SparkPredictResponse,
)
from surgisuture_vision_remote.observation_validator import ObservationValidator


def _make_validator(cal_valid: bool = True) -> ObservationValidator:
    K = np.array([[500.0, 0.0, 320.0], [0.0, 500.0, 240.0], [0.0, 0.0, 1.0]], dtype=np.float64)
    T_sc = np.array(
        [[1.0, 0.0, 0.0, 0.0], [0.0, -1.0, 0.0, 0.0], [0.0, 0.0, -1.0, 0.50], [0.0, 0.0, 0.0, 1.0]],
        dtype=np.float64,
    )
    T_bs = quaternion_translation_to_matrix(0.35, -0.03, 0.08, 0.0, 0.0, 0.0, 1.0)
    cal = CameraCalibrationModel('cal-1', cal_valid, 640, 480, K, np.zeros(5), T_sc)
    tr = RGBPlaneCoordinateTransformer(
        calibration=cal,
        plane=SupportPlaneGeometry(plane_z_m=0.0, target_pair_spacing_mm=10.0),
        require_tf_to_base_link=True,
        tf_lookup_fn=lambda _t, _s: T_bs,
    )
    return ObservationValidator(tr, min_confidence=0.6, max_observation_age_s=1.0)


def _frame(seq: int, rx_mono: float) -> PreprocessedFrame:
    return PreprocessedFrame(
        image_id=f'rgb-{seq:06d}',
        seq=seq,
        stamp_ns=seq * 1000,
        rx_mono=rx_mono,
        orig_width=640,
        orig_height=480,
        sent_width=640,
        sent_height=480,
        scale_x=1.0,
        scale_y=1.0,
        jpeg_b64='AAAA',
        encoded_bytes=4,
    )


def _spark_resp(seq: int, confidence=0.92, valid: bool = True) -> SparkPredictResponse:
    return SparkPredictResponse(
        obs_key=f'obs-{seq}',
        image_id=f'rgb-{seq:06d}',
        seq=seq,
        model_name='unetpp_spark',
        model_version='1.0',
        inference_ms=22.4,
        confidence=confidence,
        valid=valid,
        pairs=[
            PixelSuturePair(
                stitch_id=1,
                entry_px=PixelCoord(x=320.0, y=245.0),
                exit_px=PixelCoord(x=320.0, y=235.0),
            )
        ],
    )


def test_validator_accepts_fresh_calibrated_and_rejects_stale_and_out_of_order() -> None:
    val = _make_validator(cal_valid=True)

    # Fresh seq=5 -> valid!
    res1 = val.validate_and_transform(_spark_resp(5), source_frame=_frame(5, rx_mono=100.0), now_mono=100.1)
    assert res1.valid is True
    assert res1.stale_or_out_of_order is False
    assert res1.dashboard_payload['valid'] is True
    assert len(res1.dashboard_payload['pairs']) == 1

    # Out-of-order seq=4 arrives late -> rejected & marked stale_or_out_of_order!
    res_ooo = val.validate_and_transform(_spark_resp(4), source_frame=_frame(4, rx_mono=100.15), now_mono=100.2)
    assert res_ooo.valid is False
    assert res_ooo.stale_or_out_of_order is True
    assert 'out_of_order_inference_response' in res_ooo.reject_reasons

    # Stale seq=6 (age 3.0 s > 1.0 s) -> rejected!
    res_stale = val.validate_and_transform(_spark_resp(6), source_frame=_frame(6, rx_mono=97.0), now_mono=100.3)
    assert res_stale.valid is False
    assert res_stale.stale_or_out_of_order is True
    assert 'stale_inference_observation' in res_stale.reject_reasons


def test_validator_never_fabricates_when_uncalibrated_or_confidence_missing() -> None:
    val_uncal = _make_validator(cal_valid=False)
    res = val_uncal.validate_and_transform(_spark_resp(1), source_frame=_frame(1, rx_mono=10.0), now_mono=10.1)
    assert res.valid is False
    assert res.dashboard_payload['valid'] is False
    assert res.dashboard_payload['pairs'] == []
    assert 'calibration_not_validated' in res.reject_reasons

    val_cal = _make_validator(cal_valid=True)
    res_noconf = val_cal.validate_and_transform(
        _spark_resp(2, confidence=None), source_frame=_frame(2, rx_mono=10.0), now_mono=10.1
    )
    assert res_noconf.valid is False
    assert 'model_confidence_unavailable' in res_noconf.reject_reasons
