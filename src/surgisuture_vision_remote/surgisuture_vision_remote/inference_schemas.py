
"""Pydantic v2 schemas for NVIDIA Spark remote inference & Dashboard observation mapping.

Supports BOTH:
  1. Real audited NVIDIA Spark live server protocol:
       POST {base}/session -> {"token": "..."}
       POST {base}/frame/{token} (raw image/jpeg, <= 512 px max side) -> 204
       GET  {base}/result/{token} -> image/jpeg overlay + X-Points JSON header:
         {"width", "height", "pairs": [{"id", "entry_px": [x,y], "exit_px": [x,y]}],
          "needle_center": {"x", "y"} | null, "needle_pixels": int, "thread_pixels": int}
  2. Optional FastAPI M2M adapter protocol (`GET /health`, `GET /model/info`, `POST /predict`).

Guarantees zero fabricated outputs:
  - Confidence stays `None` when not produced by the remote model (e.g., Spark X-Points).
  - Explicit invalidation payloads (`valid=False`, `pairs=[]`, `reject_reasons=[...]`)
    ensure stale or unverified Vision AI targets are never presented as valid.
"""

from __future__ import annotations

import base64
from datetime import datetime, timezone
import json
import math
from typing import Any, Dict, List, Optional

from pydantic import BaseModel, ConfigDict, Field, field_validator


def utc_now_iso() -> str:
    return datetime.now(timezone.utc).strftime('%Y-%m-%dT%H:%M:%SZ')


def _finite(val: float, name: str) -> float:
    f = float(val)
    if not math.isfinite(f):
        raise ValueError(f'{name} must be finite, got {val!r}')
    return f


class PixelCoord(BaseModel):
    model_config = ConfigDict(extra='forbid')
    x: float
    y: float

    @field_validator('x', 'y')
    @classmethod
    def _val_finite(cls, v: float, info) -> float:
        return _finite(v, info.field_name)


class PixelSuturePair(BaseModel):
    """Single candidate suture entry/exit pair in image pixel coordinates."""

    model_config = ConfigDict(extra='ignore')

    stitch_id: int = Field(..., ge=1)
    entry_px: PixelCoord
    exit_px: PixelCoord
    confidence: Optional[float] = Field(default=None, ge=0.0, le=1.0)
    visible: bool = True
    in_sutured_zone: bool = False


class SparkHealthResponse(BaseModel):
    model_config = ConfigDict(extra='ignore')

    status: str
    model_loaded: bool = False
    device: Optional[str] = None
    uptime_s: Optional[float] = None


class SparkModelInfoResponse(BaseModel):
    model_config = ConfigDict(extra='ignore')

    model_name: str
    model_version: str = 'unknown'
    architecture: Optional[str] = None
    checkpoint_format: Optional[str] = None
    input_size: Optional[List[int]] = None
    supports_confidence: bool = False
    camera_source_mode: str = 'remote_client'


class SparkPredictRequest(BaseModel):
    """JSON request payload sent from Jetson to FastAPI adapter POST /predict."""

    model_config = ConfigDict(extra='forbid')

    image_id: str = Field(..., min_length=1)
    seq: int = Field(..., ge=1)
    stamp_ns: int = Field(..., ge=0)
    captured_at_utc: str = Field(default_factory=utc_now_iso)
    width: int = Field(..., gt=0)
    height: int = Field(..., gt=0)
    encoding: str = Field(default='jpeg')
    image_b64: str = Field(..., min_length=1)


class SparkPredictResponse(BaseModel):
    """Unified structured inference response from Spark live server or FastAPI adapter."""

    model_config = ConfigDict(extra='ignore')

    obs_key: str = Field(..., min_length=1)
    image_id: str = Field(..., min_length=1)
    seq: Optional[int] = None
    stamp_ns: Optional[int] = None
    captured_at_utc: Optional[str] = None
    model_name: str = Field(..., min_length=1)
    model_version: str = Field(default='unknown')
    inference_ms: float = Field(..., ge=0.0)
    confidence: Optional[float] = Field(default=None, ge=0.0, le=1.0)
    valid: bool = False
    reject_reasons: List[str] = Field(default_factory=list)
    frame_width: Optional[int] = None
    frame_height: Optional[int] = None
    mask_png_b64: Optional[str] = None
    edges_png_b64: Optional[str] = None
    overlay_jpeg_b64: Optional[str] = None
    needle_center: Optional[PixelCoord] = None
    needle_pixels: Optional[int] = None
    thread_pixels: Optional[int] = None
    incision_contours: List[List[PixelCoord]] = Field(default_factory=list)
    pairs: List[PixelSuturePair] = Field(default_factory=list)

    @field_validator('inference_ms')
    @classmethod
    def _val_ms(cls, v: float) -> float:
        return round(_finite(v, 'inference_ms'), 3)


def parse_spark_live_x_points(
    x_points_header: str,
    image_id: str,
    seq: int,
    stamp_ns: int,
    inference_ms: float,
    overlay_jpeg_bytes: Optional[bytes] = None,
    model_name: str = 'spark_surgisuture_live',
) -> SparkPredictResponse:
    """Parse actual audited Spark `GET /result/{token}` `X-Points` header + overlay JPEG.

    Does NOT fabricate a confidence score (Spark X-Points does not emit one).
    """
    raw = json.loads(x_points_header) if x_points_header else {}
    if not isinstance(raw, dict):
        raw = {}

    pairs: List[PixelSuturePair] = []
    for idx, item in enumerate(raw.get('pairs') or []):
        try:
            sid = int(item.get('id', idx + 1))
            ep = item['entry_px']
            xp = item['exit_px']
            pairs.append(
                PixelSuturePair(
                    stitch_id=max(1, sid),
                    entry_px=PixelCoord(x=float(ep[0]), y=float(ep[1])),
                    exit_px=PixelCoord(x=float(xp[0]), y=float(xp[1])),
                    confidence=None,
                    visible=True,
                    in_sutured_zone=False,
                )
            )
        except Exception:
            continue

    nc_raw = raw.get('needle_center')
    needle_center: Optional[PixelCoord] = None
    if isinstance(nc_raw, dict) and 'x' in nc_raw and 'y' in nc_raw:
        try:
            needle_center = PixelCoord(x=float(nc_raw['x']), y=float(nc_raw['y']))
        except Exception:
            needle_center = None

    needle_px = raw.get('needle_pixels')
    thread_px = raw.get('thread_pixels')
    width = raw.get('width')
    height = raw.get('height')

    overlay_b64 = (
        base64.b64encode(overlay_jpeg_bytes).decode('ascii')
        if overlay_jpeg_bytes
        else None
    )

    reject_reasons: List[str] = []
    if not pairs:
        reject_reasons.append('no_suture_pairs_detected')

    return SparkPredictResponse(
        obs_key=f'obs-spark-{seq:06d}',
        image_id=image_id,
        seq=seq,
        stamp_ns=stamp_ns,
        captured_at_utc=utc_now_iso(),
        model_name=model_name,
        model_version='live_http',
        inference_ms=round(max(0.0, float(inference_ms)), 3),
        confidence=None,  # Honestly None: live Spark X-Points does not output a confidence scalar
        valid=len(pairs) > 0,
        reject_reasons=reject_reasons,
        frame_width=int(width) if width is not None else None,
        frame_height=int(height) if height is not None else None,
        overlay_jpeg_b64=overlay_b64,
        needle_center=needle_center,
        needle_pixels=int(needle_px) if needle_px is not None else None,
        thread_pixels=int(thread_px) if thread_px is not None else None,
        pairs=pairs,
    )


class TransformedSuturePair3D(BaseModel):
    """Validated pair retaining SEPARATE 3D entry and exit coordinates in support & base_link frames."""

    model_config = ConfigDict(extra='forbid')

    stitch_id: int = Field(..., ge=1)
    entry_px: PixelCoord
    exit_px: PixelCoord
    entry_support_m: List[float] = Field(..., min_length=3, max_length=3)
    exit_support_m: List[float] = Field(..., min_length=3, max_length=3)
    midpoint_support_m: List[float] = Field(..., min_length=3, max_length=3)
    entry_base_m: Optional[List[float]] = None
    exit_base_m: Optional[List[float]] = None
    px_to_mm: float = Field(..., gt=0.0)
    spacing_mm: float = Field(..., gt=0.0)
    spacing_error_mm: float = Field(..., ge=0.0)
    margin_to_edge_mm: float
    visible: bool
    calibrated: bool
    accessible: bool
    in_sutured_zone: bool
    admissible: bool
    reject_reasons: List[str] = Field(default_factory=list)


def build_invalid_dashboard_observation(
    obs_key: str,
    reject_reasons: List[str],
    model_name: Optional[str] = None,
    inference_ms: Optional[float] = None,
) -> Dict[str, Any]:
    """Build an honest invalid/unavailable Dashboard observation matching Section 12."""
    payload: Dict[str, Any] = {
        'obs_key': obs_key,
        'valid': False,
        'pairs': [],
        'reject_reasons': list(dict.fromkeys(reject_reasons)) if reject_reasons else ['observation_invalid'],
    }
    if model_name:
        payload['model'] = model_name
    if inference_ms is not None and math.isfinite(inference_ms):
        payload['inference_ms'] = round(float(inference_ms), 2)
    return payload


def build_valid_dashboard_observation(
    obs_key: str,
    model_name: str,
    confidence: Optional[float],
    inference_ms: float,
    px_to_mm: float,
    pairs: List[TransformedSuturePair3D],
    valid: bool,
    reject_reasons: List[str],
) -> Dict[str, Any]:
    """Build a Dashboard-contract-compatible `/api/ingest/ai` & `/ws/robot` `ai` payload."""
    dashboard_pairs = []
    for p in pairs:
        dashboard_pairs.append({
            'stitch_id': p.stitch_id,
            'E': {'x': round(p.entry_px.x, 2), 'y': round(p.entry_px.y, 2)},
            'X': {'x': round(p.exit_px.x, 2), 'y': round(p.exit_px.y, 2)},
            'frame': 'support',
            'target_support_m': {
                'x': round(p.midpoint_support_m[0], 5),
                'y': round(p.midpoint_support_m[1], 5),
                'z': round(p.midpoint_support_m[2], 5),
            },
            'visible': p.visible,
            'calibrated': p.calibrated,
            'accessible': p.accessible,
            'spacing_error_mm': round(p.spacing_error_mm, 3),
            'margin_to_edge_mm': round(p.margin_to_edge_mm, 3),
            'in_sutured_zone': p.in_sutured_zone,
            'admissible': p.admissible,
        })

    out: Dict[str, Any] = {
        'obs_key': obs_key,
        'model': model_name,
        'inference_ms': round(max(0.0, float(inference_ms)), 3),
        'valid': bool(valid),
        'reject_reasons': list(dict.fromkeys(reject_reasons)),
        'px_to_mm': round(float(px_to_mm), 5),
        'pairs': dashboard_pairs,
    }
    if confidence is not None and math.isfinite(confidence):
        out['confidence'] = round(max(0.0, min(1.0, float(confidence))), 4)
    return out
