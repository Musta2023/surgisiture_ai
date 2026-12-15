"""Strict observation validator preventing stale, out-of-order, or uncalibrated AI targets."""

from __future__ import annotations

from dataclasses import dataclass, field
import time
from typing import Any, Dict, List, Optional

from surgisuture_vision_remote.coordinate_transformer import RGBPlaneCoordinateTransformer
from surgisuture_vision_remote.image_preprocessor import ImagePreprocessor, PreprocessedFrame
from surgisuture_vision_remote.inference_schemas import (
    PixelCoord,
    PixelSuturePair,
    SparkPredictResponse,
    TransformedSuturePair3D,
    build_invalid_dashboard_observation,
    build_valid_dashboard_observation,
)


@dataclass
class ValidatedObservationResult:
    """Output of the ROS 2 observation validation pipeline."""

    obs_key: str
    valid: bool
    stale_or_out_of_order: bool
    reject_reasons: List[str] = field(default_factory=list)
    pairs_3d: List[TransformedSuturePair3D] = field(default_factory=list)
    dashboard_payload: Dict[str, Any] = field(default_factory=dict)


class ObservationValidator:
    """Validates remote Spark inference results and maps them honestly to ROS 2 / Dashboard."""

    def __init__(
        self,
        transformer: RGBPlaneCoordinateTransformer,
        min_confidence: float = 0.5,
        max_observation_age_s: float = 1.5,
        require_confidence: bool = True,
    ) -> None:
        self._transformer = transformer
        self._min_confidence = float(min_confidence)
        self._max_obs_age_s = max(0.1, float(max_observation_age_s))
        self._require_confidence = bool(require_confidence)
        self._last_accepted_seq: int = 0

    def build_spark_unavailable_observation(
        self,
        reason: str = 'spark_unavailable',
        seq: int = 0,
    ) -> ValidatedObservationResult:
        obs_key = f'obs-unavailable-{seq:06d}'
        reasons = [reason]
        return ValidatedObservationResult(
            obs_key=obs_key,
            valid=False,
            stale_or_out_of_order=False,
            reject_reasons=reasons,
            pairs_3d=[],
            dashboard_payload=build_invalid_dashboard_observation(obs_key, reasons),
        )

    def validate_and_transform(
        self,
        response: SparkPredictResponse,
        source_frame: Optional[PreprocessedFrame] = None,
        now_mono: Optional[float] = None,
    ) -> ValidatedObservationResult:
        now = time.monotonic() if now_mono is None else float(now_mono)
        reasons: List[str] = list(response.reject_reasons)

        # 1. Reject stale or out-of-order inference responses (Section 14)
        frame_seq = source_frame.seq if source_frame is not None else (response.seq or 0)
        if frame_seq > 0 and frame_seq < self._last_accepted_seq:
            return ValidatedObservationResult(
                obs_key=response.obs_key,
                valid=False,
                stale_or_out_of_order=True,
                reject_reasons=['out_of_order_inference_response'],
                pairs_3d=[],
                dashboard_payload=build_invalid_dashboard_observation(
                    response.obs_key,
                    ['out_of_order_inference_response'],
                    model_name=response.model_name,
                    inference_ms=response.inference_ms,
                ),
            )

        if source_frame is not None and (now - source_frame.rx_mono) > self._max_obs_age_s:
            return ValidatedObservationResult(
                obs_key=response.obs_key,
                valid=False,
                stale_or_out_of_order=True,
                reject_reasons=['stale_inference_observation'],
                pairs_3d=[],
                dashboard_payload=build_invalid_dashboard_observation(
                    response.obs_key,
                    ['stale_inference_observation'],
                    model_name=response.model_name,
                    inference_ms=response.inference_ms,
                ),
            )

        if frame_seq > self._last_accepted_seq:
            self._last_accepted_seq = frame_seq

        # 2. Respect Spark's own validity & confidence checks (never fabricate missing confidence!)
        if not response.valid:
            if not reasons:
                reasons.append('spark_reported_invalid')
        if response.confidence is None:
            if self._require_confidence:
                reasons.append('model_confidence_unavailable')
        elif response.confidence < self._min_confidence:
            reasons.append(f'low_confidence<{self._min_confidence:.2f}')

        # 3. Validate camera calibration before emitting metric 3D targets
        if not self._transformer.calibration.is_usable():
            reasons.append('calibration_not_validated')

        if not response.pairs:
            reasons.append('no_suture_pairs_detected')

        # 4. Transform candidate pairs into separate 3D entry & exit coordinates
        transformed_pairs: List[TransformedSuturePair3D] = []
        if self._transformer.calibration.is_usable() and response.pairs:
            for raw_pair in response.pairs:
                if source_frame is not None:
                    ex, ey = ImagePreprocessor.map_pixel_to_original(
                        raw_pair.entry_px.x, raw_pair.entry_px.y, source_frame
                    )
                    xx, xy = ImagePreprocessor.map_pixel_to_original(
                        raw_pair.exit_px.x, raw_pair.exit_px.y, source_frame
                    )
                    scaled_pair = PixelSuturePair(
                        stitch_id=raw_pair.stitch_id,
                        entry_px=PixelCoord(x=ex, y=ey),
                        exit_px=PixelCoord(x=xx, y=xy),
                        confidence=raw_pair.confidence,
                        visible=raw_pair.visible,
                        in_sutured_zone=raw_pair.in_sutured_zone,
                    )
                else:
                    scaled_pair = raw_pair

                t_pair, p_reasons = self._transformer.transform_pair(scaled_pair)
                if t_pair is not None:
                    transformed_pairs.append(t_pair)
                else:
                    reasons.extend(p_reasons)

        unique_reasons = list(dict.fromkeys(reasons))
        has_admissible = any(p.admissible for p in transformed_pairs)
        confidence_ok = (response.confidence is not None) or (not self._require_confidence)
        obs_valid = (
            len(unique_reasons) == 0
            and response.valid
            and confidence_ok
            and len(transformed_pairs) > 0
            and has_admissible
        )

        if transformed_pairs and confidence_ok:
            mean_px_to_mm = sum(p.px_to_mm for p in transformed_pairs) / float(len(transformed_pairs))
            dash_payload = build_valid_dashboard_observation(
                obs_key=response.obs_key,
                model_name=response.model_name,
                confidence=response.confidence,
                inference_ms=response.inference_ms,
                px_to_mm=mean_px_to_mm,
                pairs=transformed_pairs,
                valid=obs_valid,
                reject_reasons=unique_reasons,
            )
        else:
            dash_payload = build_invalid_dashboard_observation(
                obs_key=response.obs_key,
                reject_reasons=unique_reasons or ['observation_invalid'],
                model_name=response.model_name,
                inference_ms=response.inference_ms,
            )

        return ValidatedObservationResult(
            obs_key=response.obs_key,
            valid=obs_valid,
            stale_or_out_of_order=False,
            reject_reasons=unique_reasons,
            pairs_3d=transformed_pairs,
            dashboard_payload=dash_payload,
        )
