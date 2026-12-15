"""Integration tests for SparkInferenceClient <-> deployable FastAPI Spark Inference Adapter."""

import asyncio
import importlib.util
import os
import sys

import httpx
import numpy as np

from surgisuture_vision_remote.image_preprocessor import ImagePreprocessor
from surgisuture_vision_remote.inference_schemas import (
    PixelCoord,
    PixelSuturePair,
    SparkModelInfoResponse,
)
from surgisuture_vision_remote.spark_inference_client import SparkInferenceClient

# Load spark_inference_server from spark_adapter/
_ADAPTER_PATH = os.path.abspath(
    os.path.join(os.path.dirname(__file__), '..', 'spark_adapter', 'spark_inference_server.py')
)
_SPEC = importlib.util.spec_from_file_location('spark_inference_server', _ADAPTER_PATH)
assert _SPEC is not None and _SPEC.loader is not None
_MOD = importlib.util.module_from_spec(_SPEC)
sys.modules['spark_inference_server'] = _MOD
_SPEC.loader.exec_module(_MOD)


class _DeterministicTestBackend:
    """Explicit test double representing an existing trained Spark model loaded once."""

    def __init__(self) -> None:
        self.load_calls = 0
        self._loaded = False

    def load(self) -> None:
        self.load_calls += 1
        self._loaded = True

    def is_loaded(self) -> bool:
        return self._loaded

    def device_name(self) -> str:
        return 'test-cuda:0'

    def model_info(self) -> SparkModelInfoResponse:
        return SparkModelInfoResponse(
            model_name='U-Net++',
            model_version='spark-v1',
            architecture='unetplusplus_resnet34',
            checkpoint_format='pt',
            input_size=[640, 480],
            supports_confidence=True,
            camera_source_mode='remote_client',
        )

    def infer(self, bgr_image: np.ndarray):
        h, w = bgr_image.shape[:2]
        mask = np.zeros((h, w), dtype=np.uint8)
        mask[h // 2 - 4 : h // 2 + 4, w // 2 - 40 : w // 2 + 40] = 255
        edges = np.zeros((h, w), dtype=np.uint8)
        edges[h // 2, w // 2 - 40 : w // 2 + 40] = 255
        return _MOD.RawModelPrediction(
            valid=True,
            confidence=0.93,
            mask_u8=mask,
            edges_u8=edges,
            incision_contours=[[PixelCoord(x=w / 2 - 40, y=h / 2), PixelCoord(x=w / 2 + 40, y=h / 2)]],
            pairs=[
                PixelSuturePair(
                    stitch_id=1,
                    entry_px=PixelCoord(x=w / 2.0, y=h / 2.0 + 5.0),
                    exit_px=PixelCoord(x=w / 2.0, y=h / 2.0 - 5.0),
                )
            ],
        )


def test_spark_adapter_unconfigured_fails_honestly() -> None:
    async def _run() -> None:
        app = _MOD.create_spark_adapter_app(backend=_MOD.UnconfiguredModelBackend(), api_token='')
        client = SparkInferenceClient(
            base_url='http://spark-test',
            transport=httpx.ASGITransport(app=app),
        )
        await client.start()
        try:
            h, err = await client.check_health()
            assert err is None and h is not None
            assert h.model_loaded is False

            prep = ImagePreprocessor().preprocess(
                1, 1000, 1.0, 160, 120, 'rgb8', 160 * 3, np.zeros((120, 160, 3), dtype=np.uint8).tobytes()
            )
            pred, _rtt, perr = await client.predict(prep)
            assert perr is None and pred is not None
            assert pred.valid is False
            assert pred.pairs == []
            assert 'model_not_configured' in pred.reject_reasons
        finally:
            await client.close()

    asyncio.run(_run())


def test_spark_client_and_loaded_adapter_with_auth() -> None:
    async def _run() -> None:
        backend = _DeterministicTestBackend()
        backend.load()
        app = _MOD.create_spark_adapter_app(backend=backend, api_token='spark-secret', max_concurrency=1)

        # Wrong token -> rejected (401)
        bad_client = SparkInferenceClient(
            base_url='http://spark-test',
            api_token='wrong',
            transport=httpx.ASGITransport(app=app),
        )
        prep = ImagePreprocessor().preprocess(
            1, 2000, 1.0, 160, 120, 'rgb8', 160 * 3, np.full((120, 160, 3), 150, dtype=np.uint8).tobytes()
        )
        await bad_client.start()
        try:
            pred_bad, _rtt, err_bad = await bad_client.predict(prep)
            assert pred_bad is None and err_bad is not None and '401' in err_bad
        finally:
            await bad_client.close()

        # Valid token -> returns real mask, edges, contours, pairs & measured inference_ms
        good_client = SparkInferenceClient(
            base_url='http://spark-test',
            api_token='spark-secret',
            transport=httpx.ASGITransport(app=app),
        )
        await good_client.start()
        try:
            h, _ = await good_client.check_health()
            info, _ = await good_client.get_model_info()
            assert h is not None and h.model_loaded is True
            assert info is not None and info.model_name == 'U-Net++'

            pred, rtt_ms, err = await good_client.predict(prep)
            assert err is None and pred is not None
            assert pred.valid is True
            assert pred.confidence == 0.93
            assert pred.mask_png_b64 is not None
            assert pred.edges_png_b64 is not None
            assert len(pred.pairs) == 1
            assert rtt_ms >= 0.0
            assert backend.load_calls == 1
        finally:
            await good_client.close()

    asyncio.run(_run())
