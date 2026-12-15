"""Tests for the real audited NVIDIA Spark /session -> /frame/{token} -> /result/{token} + X-Points protocol."""

import asyncio
import json

import cv2
import httpx
import numpy as np
import pytest

from surgisuture_vision_remote.coordinate_transformer import (
    CameraCalibrationModel,
    RGBPlaneCoordinateTransformer,
    SupportPlaneGeometry,
    quaternion_translation_to_matrix,
)
from surgisuture_vision_remote.image_preprocessor import ImagePreprocessor
from surgisuture_vision_remote.inference_schemas import parse_spark_live_x_points
from surgisuture_vision_remote.observation_validator import ObservationValidator
from surgisuture_vision_remote.spark_inference_client import (
    SparkInferenceClient,
    normalize_spark_base_url,
)


def test_normalize_spark_phone_url() -> None:
    base, tok = normalize_spark_base_url(
        'https://spark-20d1.taild68166.ts.net/SECRET_PREFIX/phone/PHONE_TOK_123'
    )
    assert base == 'https://spark-20d1.taild68166.ts.net/SECRET_PREFIX'
    assert tok == 'PHONE_TOK_123'


def test_parse_real_spark_x_points_header_never_fabricates_confidence() -> None:
    real_header = json.dumps({
        'width': 512,
        'height': 384,
        'pairs': [
            {'id': 1, 'entry_px': [145, 174], 'exit_px': [144, 171]},
            {'id': 2, 'entry_px': [234, 222], 'exit_px': [234, 224]},
        ],
        'needle_center': {'x': 229, 'y': 209},
        'needle_pixels': 965,
        'thread_pixels': 0,
    })
    parsed = parse_spark_live_x_points(
        x_points_header=real_header,
        image_id='rgb-000001',
        seq=1,
        stamp_ns=12345,
        inference_ms=225.4,
        overlay_jpeg_bytes=b'\xff\xd8\xff\xd9',
    )
    assert parsed.valid is True
    assert parsed.confidence is None  # Strictly NOT fabricated!
    assert len(parsed.pairs) == 2
    assert parsed.needle_center is not None and parsed.needle_center.x == 229
    assert parsed.needle_pixels == 965
    assert parsed.thread_pixels == 0
    assert parsed.overlay_jpeg_b64 is not None


def test_spark_live_session_client_renews_expired_session_and_parses_x_points() -> None:
    async def _run() -> None:
        state = {'sess_count': 0, 'frame_calls': 0}
        _, jpg = cv2.imencode('.jpg', np.full((384, 512, 3), 128, dtype=np.uint8))
        overlay_bytes = jpg.tobytes()

        x_points = json.dumps({
            'width': 512,
            'height': 384,
            'pairs': [{'id': 1, 'entry_px': [256, 196], 'exit_px': [256, 188]}],
            'needle_center': {'x': 220, 'y': 190},
            'needle_pixels': 512,
            'thread_pixels': 40,
        })

        def _handler(req: httpx.Request) -> httpx.Response:
            path = req.url.path
            if path.endswith('/session') and req.method == 'POST':
                state['sess_count'] += 1
                return httpx.Response(200, json={'token': f'tok_{state["sess_count"]}'})
            if '/frame/' in path and req.method == 'POST':
                state['frame_calls'] += 1
                # Simulate expired session on first frame call -> client must auto-renew!
                if state['frame_calls'] == 1:
                    return httpx.Response(404, text='Session expired')
                return httpx.Response(204)
            if '/result/' in path and req.method == 'GET':
                return httpx.Response(
                    200,
                    content=overlay_bytes,
                    headers={'Content-Type': 'image/jpeg', 'X-Points': x_points},
                )
            return httpx.Response(404)

        client = SparkInferenceClient(
            base_url='https://spark-20d1.taild68166.ts.net/TEST_PREFIX',
            protocol='spark_live_session',
            transport=httpx.MockTransport(_handler),
        )
        prep = ImagePreprocessor(max_side=512, jpeg_quality=75).preprocess(
            seq=1,
            stamp_ns=1000,
            rx_mono=10.0,
            width=640,
            height=480,
            encoding='rgb8',
            step=640 * 3,
            data=np.full((480, 640, 3), 180, dtype=np.uint8).tobytes(),
        )
        assert prep.sent_width == 512 and prep.sent_height == 384
        assert prep.scale_x == pytest.approx(1.25)

        await client.start()
        try:
            pred, rtt_ms, err = await client.predict(prep)
            assert err is None and pred is not None
            assert state['sess_count'] == 2  # Initial + automatic 404 renewal
            assert pred.valid is True
            assert pred.confidence is None
            assert pred.needle_pixels == 512
            assert rtt_ms >= 0.0

            # Validate through ObservationValidator with require_confidence=False
            K = np.array([[500.0, 0.0, 320.0], [0.0, 500.0, 240.0], [0.0, 0.0, 1.0]], dtype=np.float64)
            T_sc = np.array(
                [[1.0, 0.0, 0.0, 0.0], [0.0, -1.0, 0.0, 0.0], [0.0, 0.0, -1.0, 0.50], [0.0, 0.0, 0.0, 1.0]],
                dtype=np.float64,
            )
            T_bs = quaternion_translation_to_matrix(0.35, -0.03, 0.08, 0.0, 0.0, 0.0, 1.0)
            tr = RGBPlaneCoordinateTransformer(
                calibration=CameraCalibrationModel('cal-c920', True, 640, 480, K, np.zeros(5), T_sc),
                plane=SupportPlaneGeometry(plane_z_m=0.0, target_pair_spacing_mm=10.0),
                require_tf_to_base_link=True,
                tf_lookup_fn=lambda _t, _s: T_bs,
            )
            val = ObservationValidator(tr, require_confidence=False, max_observation_age_s=2.0)
            vres = val.validate_and_transform(pred, source_frame=prep, now_mono=10.2)
            assert vres.valid is True
            assert 'confidence' not in vres.dashboard_payload  # Never fabricated!
            assert len(vres.pairs_3d) == 1
            # 8 px * 1.25 scale = 10 px -> 10.0 mm spacing on calibrated plane!
            assert vres.pairs_3d[0].spacing_mm == pytest.approx(10.0, abs=0.1)

            # Also verify spark_phone_poll mode
            phone_client = SparkInferenceClient(
                base_url='https://spark-20d1.taild68166.ts.net/TEST_PREFIX/phone/tok_2',
                protocol='spark_phone_poll',
                transport=httpx.MockTransport(_handler),
            )
            await phone_client.start()
            try:
                p_pred, _, p_err = await phone_client.poll_phone_result()
                assert p_err is None and p_pred is not None and p_pred.valid is True
            finally:
                await phone_client.close()
        finally:
            await client.close()

    asyncio.run(_run())
