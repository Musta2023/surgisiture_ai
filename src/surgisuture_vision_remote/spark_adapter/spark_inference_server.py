#!/usr/bin/env python3
"""Lightweight FastAPI Machine-to-Machine Inference Adapter for NVIDIA Spark (spark-20d1).

DEPLOYMENT TARGET: NVIDIA Spark ONLY (100.75.244.79) — do NOT run Vision AI locally on Jetson.

Design goals (Sections 7 & 10):
  - Runs alongside (does NOT replace) the existing Spark web application.
  - Loads the existing trained model checkpoint ONCE during FastAPI startup (`lifespan`)
    without retraining or exporting to ONNX.
  - Preserves the team's original preprocessing and post-processing by loading a
    pluggable `SparkModelBackend` factory configured via `SPARK_MODEL_MODULE=pkg.mod:create_backend`.
  - Enforces bounded async concurrency (`asyncio.Semaphore`) and optional Bearer auth.
  - Fails honestly when no model backend is configured (`model_loaded=False`,
    `valid=False`, `reject_reasons=["model_not_configured"]`) — NEVER fabricates outputs.

Endpoints:
  - GET /health
  - GET /model/info
  - POST /predict
"""

from __future__ import annotations

import asyncio
import base64
from contextlib import asynccontextmanager
from dataclasses import dataclass, field
import hmac
import importlib
import logging
import os
import time
from typing import Any, Callable, Dict, List, Optional, Protocol

import cv2
from fastapi import Depends, FastAPI, Header, HTTPException, status
import numpy as np

from surgisuture_vision_remote.inference_schemas import (
    PixelCoord,
    PixelSuturePair,
    SparkHealthResponse,
    SparkModelInfoResponse,
    SparkPredictRequest,
    SparkPredictResponse,
)

logger = logging.getLogger(__name__)


@dataclass
class RawModelPrediction:
    """Output returned by a concrete Spark model backend wrapper."""

    valid: bool
    reject_reasons: List[str] = field(default_factory=list)
    confidence: Optional[float] = None
    mask_u8: Optional[np.ndarray] = None
    edges_u8: Optional[np.ndarray] = None
    incision_contours: List[List[PixelCoord]] = field(default_factory=list)
    pairs: List[PixelSuturePair] = field(default_factory=list)


class SparkModelBackend(Protocol):
    """Interface wrapping the existing trained Spark Vision AI model."""

    def load(self) -> None:
        """Load trained checkpoint into GPU/CPU memory once at server startup."""
        ...

    def is_loaded(self) -> bool: ...

    def device_name(self) -> str: ...

    def model_info(self) -> SparkModelInfoResponse: ...

    def infer(self, bgr_image: np.ndarray) -> RawModelPrediction:
        """Run original preprocessing, model forward pass, and post-processing on one BGR image."""
        ...


class UnconfiguredModelBackend:
    """Honest fail-closed placeholder used until SPARK_MODEL_MODULE points to the real Spark model."""

    def load(self) -> None:
        logger.warning(
            'SPARK_MODEL_MODULE not configured; Spark adapter will report model_loaded=False '
            'and valid=False without fabricating outputs.'
        )

    def is_loaded(self) -> bool:
        return False

    def device_name(self) -> str:
        return 'unconfigured'

    def model_info(self) -> SparkModelInfoResponse:
        return SparkModelInfoResponse(
            model_name='unconfigured',
            model_version='0.0.0',
            architecture='none',
            checkpoint_format='none',
            supports_confidence=False,
            camera_source_mode='remote_client',
        )

    def infer(self, bgr_image: np.ndarray) -> RawModelPrediction:
        _ = bgr_image
        return RawModelPrediction(
            valid=False,
            reject_reasons=['model_not_configured'],
            confidence=None,
            pairs=[],
        )


def load_backend_from_env() -> SparkModelBackend:
    """Instantiate backend via `SPARK_MODEL_MODULE=module.path:factory_fn`."""
    spec = os.environ.get('SPARK_MODEL_MODULE', '').strip()
    if not spec:
        return UnconfiguredModelBackend()
    if ':' not in spec:
        raise ValueError(f'SPARK_MODEL_MODULE must have format "package.module:factory", got: {spec!r}')
    mod_name, attr_name = spec.split(':', 1)
    mod = importlib.import_module(mod_name)
    factory: Callable[[], SparkModelBackend] = getattr(mod, attr_name)
    return factory()


def _encode_mono_png_b64(img: Optional[np.ndarray]) -> Optional[str]:
    if img is None:
        return None
    ok, buf = cv2.imencode('.png', img)
    if not ok:
        return None
    return base64.b64encode(buf.tobytes()).decode('ascii')


def create_spark_adapter_app(
    backend: Optional[SparkModelBackend] = None,
    api_token: Optional[str] = None,
    max_concurrency: int = 1,
) -> FastAPI:
    """Build the FastAPI Spark inference adapter app (load model once at startup)."""
    resolved_backend: SparkModelBackend = backend if backend is not None else load_backend_from_env()
    expected_token = (os.environ.get('SPARK_API_TOKEN', '') if api_token is None else api_token).strip()
    sem = asyncio.Semaphore(max(1, int(max_concurrency)))
    start_mono = time.monotonic()
    obs_counter = {'n': 0}

    @asynccontextmanager
    async def _lifespan(_app: FastAPI):
        # Load trained model ONCE at server startup (never per-request!)
        if not resolved_backend.is_loaded():
            await asyncio.to_thread(resolved_backend.load)
        yield

    app = FastAPI(
        title='SURGISUTURE AI — NVIDIA Spark Vision AI Inference Adapter',
        version='0.1.0',
        lifespan=_lifespan,
    )

    def _verify_auth(
        authorization: Optional[str] = Header(default=None),
        x_api_key: Optional[str] = Header(default=None),
    ) -> None:
        if not expected_token:
            return
        supplied: Optional[str] = None
        if authorization:
            parts = authorization.strip().split(' ', 1)
            if len(parts) == 2 and parts[0].lower() == 'bearer':
                supplied = parts[1].strip()
        if supplied is None and x_api_key:
            supplied = x_api_key.strip()
        if not supplied or not hmac.compare_digest(supplied, expected_token):
            raise HTTPException(
                status_code=status.HTTP_401_UNAUTHORIZED,
                detail='Invalid or missing Spark inference API token.',
            )

    @app.get('/health', response_model=SparkHealthResponse)
    async def health() -> SparkHealthResponse:
        return SparkHealthResponse(
            status='ok' if resolved_backend.is_loaded() else 'degraded',
            model_loaded=resolved_backend.is_loaded(),
            device=resolved_backend.device_name(),
            uptime_s=round(time.monotonic() - start_mono, 1),
        )

    @app.get('/model/info', response_model=SparkModelInfoResponse)
    async def model_info() -> SparkModelInfoResponse:
        return resolved_backend.model_info()

    @app.post('/predict', response_model=SparkPredictResponse, dependencies=[Depends(_verify_auth)])
    async def predict(req: SparkPredictRequest) -> SparkPredictResponse:
        try:
            raw_bytes = base64.b64decode(req.image_b64)
            arr = np.frombuffer(raw_bytes, dtype=np.uint8)
            bgr = cv2.imdecode(arr, cv2.IMREAD_COLOR)
        except Exception as exc:
            raise HTTPException(status_code=400, detail=f'Invalid base64 image payload: {exc}') from exc

        if bgr is None:
            raise HTTPException(status_code=400, detail='Unable to decode image buffer')

        obs_counter['n'] += 1
        obs_key = f'obs-spark-{req.seq:06d}-{obs_counter["n"]:04d}'
        info = resolved_backend.model_info()

        async with sem:
            t0 = time.monotonic()
            pred = await asyncio.to_thread(resolved_backend.infer, bgr)
            inference_ms = round((time.monotonic() - t0) * 1000.0, 3)

        return SparkPredictResponse(
            obs_key=obs_key,
            image_id=req.image_id,
            seq=req.seq,
            stamp_ns=req.stamp_ns,
            captured_at_utc=req.captured_at_utc,
            model_name=info.model_name,
            model_version=info.model_version,
            inference_ms=inference_ms,
            confidence=pred.confidence,
            valid=pred.valid,
            reject_reasons=list(pred.reject_reasons),
            mask_png_b64=_encode_mono_png_b64(pred.mask_u8),
            edges_png_b64=_encode_mono_png_b64(pred.edges_u8),
            incision_contours=pred.incision_contours,
            pairs=pred.pairs,
        )

    return app


def main() -> None:
    import uvicorn

    host = os.environ.get('SPARK_BIND_HOST', '100.75.244.79')
    port = int(os.environ.get('SPARK_BIND_PORT', '8100'))
    max_conc = int(os.environ.get('SPARK_MAX_CONCURRENCY', '1'))
    app = create_spark_adapter_app(max_concurrency=max_conc)
    uvicorn.run(app, host=host, port=port, log_level='info')


if __name__ == '__main__':
    main()
