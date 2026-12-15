"""Tests for Spark inference schemas, Dashboard observation builders, and image preprocessing."""

import base64
import cv2
import numpy as np
import pytest

from surgisuture_vision_remote.image_preprocessor import (
    ImagePreprocessor,
    decode_b64_png_to_mono8,
)
from surgisuture_vision_remote.inference_schemas import (
    PixelCoord,
    PixelSuturePair,
    SparkPredictResponse,
    build_invalid_dashboard_observation,
)


def test_image_preprocessor_preserves_pixel_scale_and_decodes_png() -> None:
    prep = ImagePreprocessor(resize_width=320, resize_height=240, jpeg_quality=80)
    rgb = np.zeros((480, 640, 3), dtype=np.uint8)
    rgb[100:200, 200:400, 0] = 220

    frame = prep.preprocess(
        seq=7,
        stamp_ns=1234567890,
        rx_mono=10.0,
        width=640,
        height=480,
        encoding='rgb8',
        step=640 * 3,
        data=rgb.tobytes(),
    )
    assert frame.orig_width == 640 and frame.orig_height == 480
    assert frame.sent_width == 320 and frame.sent_height == 240
    assert frame.scale_x == pytest.approx(2.0)
    assert frame.scale_y == pytest.approx(2.0)
    assert frame.encoded_bytes > 100

    ox, oy = ImagePreprocessor.map_pixel_to_original(150.0, 120.0, frame)
    assert (ox, oy) == pytest.approx((300.0, 240.0))

    # Encode a mono mask PNG and decode back to target orig resolution
    mask = np.zeros((240, 320), dtype=np.uint8)
    mask[80:160, 100:220] = 255
    ok, png_buf = cv2.imencode('.png', mask)
    assert ok
    b64_png = base64.b64encode(png_buf.tobytes()).decode('ascii')
    decoded = decode_b64_png_to_mono8(b64_png, target_width=640, target_height=480)
    assert decoded is not None
    assert decoded.shape == (480, 640)
    assert int(decoded.max()) == 255


def test_invalid_dashboard_observation_never_fabricates_fields() -> None:
    obs = build_invalid_dashboard_observation('obs-spark-offline-01', ['spark_unavailable'])
    assert obs == {
        'obs_key': 'obs-spark-offline-01',
        'valid': False,
        'pairs': [],
        'reject_reasons': ['spark_unavailable'],
    }
    assert 'confidence' not in obs
    assert 'px_to_mm' not in obs


def test_spark_predict_response_validation() -> None:
    resp = SparkPredictResponse(
        obs_key='obs-001',
        image_id='rgb-000001',
        seq=1,
        model_name='incision_seg',
        model_version='1.0',
        inference_ms=14.2,
        confidence=0.91,
        valid=True,
        pairs=[
            PixelSuturePair(
                stitch_id=1,
                entry_px=PixelCoord(x=300, y=220),
                exit_px=PixelCoord(x=300, y=260),
            )
        ],
    )
    assert resp.pairs[0].entry_px.y == 220
