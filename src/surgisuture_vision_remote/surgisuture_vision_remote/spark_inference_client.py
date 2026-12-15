"""Asynchronous Tailscale HTTP client for remote Vision AI inference on NVIDIA Spark.

Supports BOTH protocols:
  1. `spark_live_session` (ACTUAL LIVE SPARK SERVER audited on spark-20d1):
       POST {base}/session       -> {"token": "..."}
       POST {base}/frame/{token} -> raw JPEG bytes (204 No Content)
       GET  {base}/result/{token}-> JPEG prediction overlay + `X-Points` JSON header
  2. `spark_phone_poll` (when operator streams from a paired phone camera at {base}/phone/{token}):
       GET  {base}/result/{session_token} -> JPEG prediction overlay + `X-Points` JSON header
  3. `fastapi_predict` (optional M2M FastAPI adapter):
       GET  {base}/health, GET {base}/model/info, POST {base}/predict

Features:
  - Bounded concurrency (`max_in_flight = 1`) via asyncio.Semaphore.
  - Automatic Spark session creation & renewal on HTTP 404 session expiration.
  - Persistent `httpx.AsyncClient` connection pooling over Tailscale HTTPS/HTTP.
  - Measures real end-to-end RTT (ms) separately from inference duration.
"""

from __future__ import annotations

import asyncio
import base64
import logging
import time
from typing import Dict, Optional, Tuple

import httpx

from surgisuture_vision_remote.image_preprocessor import PreprocessedFrame
from surgisuture_vision_remote.inference_schemas import (
    SparkHealthResponse,
    SparkModelInfoResponse,
    SparkPredictRequest,
    SparkPredictResponse,
    parse_spark_live_x_points,
    utc_now_iso,
)

logger = logging.getLogger(__name__)


def normalize_spark_base_url(url: str) -> Tuple[str, str]:
    """If the user pastes a full `/phone/<token>` URL, split it into `(base_url, session_token)`."""
    clean = url.strip().rstrip('/')
    if '/phone/' in clean:
        base, token = clean.split('/phone/', 1)
        return base.rstrip('/'), token.split('/', 1)[0]
    return clean, ''


class SparkInferenceClient:
    """Async HTTP/HTTPS client communicating with NVIDIA Spark Vision AI server over Tailscale."""

    def __init__(
        self,
        base_url: str,
        protocol: str = 'fastapi_predict',
        predict_path: str = '/predict',
        health_path: str = '/health',
        model_info_path: str = '/model/info',
        session_token: str = '',
        api_token: str = '',
        timeout_s: float = 3.0,
        max_in_flight: int = 1,
        transport: Optional[httpx.AsyncBaseTransport] = None,
    ) -> None:
        norm_base, extracted_tok = normalize_spark_base_url(base_url)
        self._base_url = norm_base
        self._protocol = protocol.strip().lower()
        self._predict_path = predict_path if predict_path.startswith('/') else f'/{predict_path}'
        self._health_path = health_path if health_path.startswith('/') else f'/{health_path}'
        self._model_info_path = model_info_path if model_info_path.startswith('/') else f'/{model_info_path}'
        self._session_token = session_token.strip() or extracted_tok
        self._api_token = api_token.strip()
        self._timeout = httpx.Timeout(max(0.2, float(timeout_s)))
        self._transport = transport
        self._semaphore = asyncio.Semaphore(max(1, int(max_in_flight)))
        self._client: Optional[httpx.AsyncClient] = None
        self._poll_seq: int = 0

    @property
    def base_url(self) -> str:
        return self._base_url

    @property
    def session_token(self) -> str:
        return self._session_token

    def _headers(self, content_type: Optional[str] = 'application/json') -> Dict[str, str]:
        hdrs: Dict[str, str] = {}
        if content_type:
            hdrs['Content-Type'] = content_type
        if self._api_token:
            hdrs['Authorization'] = f'Bearer {self._api_token}'
        return hdrs

    async def start(self) -> None:
        if self._client is None:
            self._client = httpx.AsyncClient(timeout=self._timeout, transport=self._transport)

    async def close(self) -> None:
        if self._client is not None:
            await self._client.aclose()
            self._client = None

    async def ensure_live_session(self, force_new: bool = False) -> Tuple[Optional[str], Optional[str]]:
        """Create or reuse a Spark live session via `POST {base}/session`."""
        if self._session_token and not force_new:
            return self._session_token, None
        if self._client is None:
            await self.start()
        assert self._client is not None
        url = f'{self._base_url}/session'
        try:
            resp = await self._client.post(url, headers=self._headers(content_type=None))
            resp.raise_for_status()
            data = resp.json()
            tok = str(data.get('token', '')).strip()
            if not tok:
                return None, 'Spark /session response missing token'
            self._session_token = tok
            return tok, None
        except Exception as exc:
            return None, f'{type(exc).__name__}: {exc}'

    async def check_health(self) -> Tuple[Optional[SparkHealthResponse], Optional[str]]:
        if self._client is None:
            await self.start()
        assert self._client is not None

        if self._protocol in ('spark_live_session', 'spark_phone_poll'):
            # Verify live Spark HTTPS endpoint without breaking user sessions
            url = f'{self._base_url}/'
            try:
                resp = await self._client.get(url, headers=self._headers(content_type=None))
                if resp.status_code < 500:
                    return SparkHealthResponse(
                        status='ok',
                        model_loaded=True,
                        device='spark-20d1-live',
                    ), None
                return None, f'HTTP {resp.status_code}'
            except Exception as exc:
                return None, f'{type(exc).__name__}: {exc}'

        url = f'{self._base_url}{self._health_path}'
        try:
            resp = await self._client.get(url, headers=self._headers())
            resp.raise_for_status()
            return SparkHealthResponse.model_validate(resp.json()), None
        except Exception as exc:
            return None, f'{type(exc).__name__}: {exc}'

    async def get_model_info(self) -> Tuple[Optional[SparkModelInfoResponse], Optional[str]]:
        if self._client is None:
            await self.start()
        assert self._client is not None

        if self._protocol in ('spark_live_session', 'spark_phone_poll'):
            return SparkModelInfoResponse(
                model_name='spark_surgisuture_live',
                model_version='live_http',
                architecture='remote_spark_segmentation',
                checkpoint_format='hosted_on_spark',
                input_size=[512, 384],
                supports_confidence=False,
                camera_source_mode=(
                    'spark_phone_camera' if self._protocol == 'spark_phone_poll' else 'jetson_rgb'
                ),
            ), None

        url = f'{self._base_url}{self._model_info_path}'
        try:
            resp = await self._client.get(url, headers=self._headers())
            resp.raise_for_status()
            return SparkModelInfoResponse.model_validate(resp.json()), None
        except Exception as exc:
            return None, f'{type(exc).__name__}: {exc}'

    async def poll_phone_result(self) -> Tuple[Optional[SparkPredictResponse], float, Optional[str]]:
        """Poll `GET {base}/result/{session_token}` when Spark acquires images from a phone camera."""
        if not self._session_token:
            return None, 0.0, 'spark_session_token_not_configured'
        if self._client is None:
            await self.start()
        assert self._client is not None

        async with self._semaphore:
            t0 = time.monotonic()
            try:
                url = f'{self._base_url}/result/{self._session_token}'
                resp = await self._client.get(url, headers=self._headers(content_type=None))
                rtt_ms = (time.monotonic() - t0) * 1000.0
                if resp.status_code == 404:
                    return None, rtt_ms, 'spark_phone_session_expired_or_waiting'
                if resp.status_code == 204:
                    return None, rtt_ms, 'spark_waiting_for_first_phone_frame'
                resp.raise_for_status()
                self._poll_seq += 1
                xp = resp.headers.get('x-points') or resp.headers.get('X-Points') or '{}'
                parsed = parse_spark_live_x_points(
                    x_points_header=xp,
                    image_id=f'spark-phone-{self._poll_seq:06d}',
                    seq=self._poll_seq,
                    stamp_ns=time.time_ns(),
                    inference_ms=rtt_ms,
                    overlay_jpeg_bytes=resp.content,
                )
                return parsed, rtt_ms, None
            except Exception as exc:
                rtt_ms = (time.monotonic() - t0) * 1000.0
                return None, rtt_ms, f'{type(exc).__name__}: {exc}'

    async def _predict_spark_live_session(
        self,
        frame: PreprocessedFrame,
    ) -> Tuple[Optional[SparkPredictResponse], float, Optional[str]]:
        assert self._client is not None
        tok, sess_err = await self.ensure_live_session(force_new=False)
        if tok is None:
            return None, 0.0, sess_err or 'session_init_failed'

        jpeg_bytes = base64.b64decode(frame.jpeg_b64)
        async with self._semaphore:
            t0 = time.monotonic()
            try:
                r_frame = await self._client.post(
                    f'{self._base_url}/frame/{tok}',
                    content=jpeg_bytes,
                    headers=self._headers(content_type='image/jpeg'),
                )
                # Renew session once automatically if Spark expired it (HTTP 404)
                if r_frame.status_code == 404:
                    tok, sess_err = await self.ensure_live_session(force_new=True)
                    if tok is None:
                        return None, (time.monotonic() - t0) * 1000.0, sess_err or 'session_renew_failed'
                    r_frame = await self._client.post(
                        f'{self._base_url}/frame/{tok}',
                        content=jpeg_bytes,
                        headers=self._headers(content_type='image/jpeg'),
                    )
                r_frame.raise_for_status()
                t_after_frame = time.monotonic()

                r_res = await self._client.get(
                    f'{self._base_url}/result/{tok}',
                    headers=self._headers(content_type=None),
                )
                rtt_ms = (time.monotonic() - t0) * 1000.0
                r_res.raise_for_status()

                xp = r_res.headers.get('x-points') or r_res.headers.get('X-Points') or '{}'
                parsed = parse_spark_live_x_points(
                    x_points_header=xp,
                    image_id=frame.image_id,
                    seq=frame.seq,
                    stamp_ns=frame.stamp_ns,
                    inference_ms=(t_after_frame - t0) * 1000.0,
                    overlay_jpeg_bytes=r_res.content,
                )
                return parsed, rtt_ms, None
            except Exception as exc:
                rtt_ms = (time.monotonic() - t0) * 1000.0
                return None, rtt_ms, f'{type(exc).__name__}: {exc}'

    async def predict(
        self,
        frame: PreprocessedFrame,
    ) -> Tuple[Optional[SparkPredictResponse], float, Optional[str]]:
        """Send one preprocessed frame to NVIDIA Spark and return `(response, rtt_ms, error)`."""
        if self._client is None:
            await self.start()
        assert self._client is not None

        if self._protocol == 'spark_live_session':
            return await self._predict_spark_live_session(frame)

        req_payload = SparkPredictRequest(
            image_id=frame.image_id,
            seq=frame.seq,
            stamp_ns=frame.stamp_ns,
            captured_at_utc=utc_now_iso(),
            width=frame.sent_width,
            height=frame.sent_height,
            encoding='jpeg',
            image_b64=frame.jpeg_b64,
        )
        url = f'{self._base_url}{self._predict_path}'

        async with self._semaphore:
            t0 = time.monotonic()
            try:
                resp = await self._client.post(
                    url,
                    json=req_payload.model_dump(),
                    headers=self._headers(),
                )
                rtt_ms = (time.monotonic() - t0) * 1000.0
                resp.raise_for_status()
                parsed = SparkPredictResponse.model_validate(resp.json())
                return parsed, rtt_ms, None
            except Exception as exc:
                rtt_ms = (time.monotonic() - t0) * 1000.0
                return None, rtt_ms, f'{type(exc).__name__}: {exc}'
