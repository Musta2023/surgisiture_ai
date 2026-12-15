"""Thread-safe health, latency, FPS, and bandwidth monitor for Remote Vision AI."""

from __future__ import annotations

import threading
import time
from typing import Any, Dict, Optional


class VisionHealthMonitor:
    """Tracks Spark connectivity, inference RTT/GPU latency, FPS, drops, and bandwidth."""

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._start_mono = time.monotonic()

        self._spark_reachable: bool = False
        self._spark_model_loaded: bool = False
        self._spark_model_name: str = 'unknown'
        self._spark_model_version: str = 'unknown'
        self._spark_last_error: str = ''

        self._requests_ok: int = 0
        self._requests_err: int = 0
        self._valid_observations: int = 0
        self._invalid_observations: int = 0
        self._dropped_stale_or_ooo: int = 0
        self._skipped_frames_backpressure: int = 0

        self._last_rtt_ms: Optional[float] = None
        self._ema_rtt_ms: float = 0.0
        self._last_spark_inference_ms: Optional[float] = None
        self._ema_inference_hz: float = 0.0
        self._prev_obs_mono: float = 0.0

        self._tx_bytes_total: int = 0
        self._tx_window_bytes: int = 0
        self._tx_window_start: float = time.monotonic()
        self._tx_kbps: float = 0.0

    def record_spark_health(
        self,
        reachable: bool,
        model_loaded: bool = False,
        model_name: Optional[str] = None,
        model_version: Optional[str] = None,
        error: str = '',
    ) -> None:
        with self._lock:
            self._spark_reachable = reachable
            self._spark_model_loaded = model_loaded
            if model_name:
                self._spark_model_name = model_name
            if model_version:
                self._spark_model_version = model_version
            self._spark_last_error = error

    def record_inference_success(
        self,
        rtt_ms: float,
        spark_inference_ms: float,
        tx_bytes: int,
        obs_valid: bool,
    ) -> None:
        now = time.monotonic()
        with self._lock:
            self._spark_reachable = True
            self._spark_last_error = ''
            self._requests_ok += 1
            if obs_valid:
                self._valid_observations += 1
            else:
                self._invalid_observations += 1

            self._last_rtt_ms = round(rtt_ms, 2)
            self._ema_rtt_ms = rtt_ms if self._ema_rtt_ms <= 0.0 else (0.8 * self._ema_rtt_ms + 0.2 * rtt_ms)
            self._last_spark_inference_ms = round(spark_inference_ms, 2)

            if self._prev_obs_mono > 0.0:
                dt = now - self._prev_obs_mono
                if dt > 1e-4:
                    inst = 1.0 / dt
                    self._ema_inference_hz = (
                        inst if self._ema_inference_hz <= 0.0 else (0.85 * self._ema_inference_hz + 0.15 * inst)
                    )
            self._prev_obs_mono = now

            self._tx_bytes_total += tx_bytes
            self._tx_window_bytes += tx_bytes
            elapsed = now - self._tx_window_start
            if elapsed >= 2.0:
                self._tx_kbps = round((self._tx_window_bytes / 1024.0) / elapsed, 2)
                self._tx_window_bytes = 0
                self._tx_window_start = now

    def record_inference_error(self, error: str) -> None:
        with self._lock:
            self._spark_reachable = False
            self._requests_err += 1
            self._invalid_observations += 1
            self._spark_last_error = error

    def record_stale_or_ooo_drop(self) -> None:
        with self._lock:
            self._dropped_stale_or_ooo += 1

    def record_backpressure_skip(self) -> None:
        with self._lock:
            self._skipped_frames_backpressure += 1

    def snapshot(self) -> Dict[str, Any]:
        now = time.monotonic()
        with self._lock:
            return {
                'uptime_s': round(now - self._start_mono, 1),
                'spark': {
                    'reachable': self._spark_reachable,
                    'model_loaded': self._spark_model_loaded,
                    'model_name': self._spark_model_name,
                    'model_version': self._spark_model_version,
                    'last_error': self._spark_last_error,
                },
                'inference': {
                    'requests_ok': self._requests_ok,
                    'requests_err': self._requests_err,
                    'valid_observations': self._valid_observations,
                    'invalid_observations': self._invalid_observations,
                    'dropped_stale_or_ooo': self._dropped_stale_or_ooo,
                    'skipped_frames_backpressure': self._skipped_frames_backpressure,
                    'rate_hz': round(self._ema_inference_hz, 2),
                    'last_rtt_ms': self._last_rtt_ms,
                    'ema_rtt_ms': round(self._ema_rtt_ms, 2),
                    'last_spark_inference_ms': self._last_spark_inference_ms,
                },
                'bandwidth': {
                    'tx_total_kb': round(self._tx_bytes_total / 1024.0, 2),
                    'tx_rate_kbps': self._tx_kbps,
                },
            }
