"""Thread-safe communication and data-freshness health monitor for the Dashboard Bridge."""

from __future__ import annotations

from dataclasses import dataclass
import threading
import time
from typing import Any, Dict, Optional


@dataclass
class EndpointStats:
    sent_ok: int = 0
    sent_err: int = 0
    dropped: int = 0
    last_status_code: Optional[int] = None
    last_error: str = ''
    last_sent_mono: float = 0.0


class CommunicationHealthMonitor:
    """Tracks WebSocket (/ws/robot or /ws/twin), REST, freshness, bandwidth, and command health."""

    def __init__(self, stale_timeout_s: float = 1.0, ws_transport: str = 'twin') -> None:
        self._lock = threading.Lock()
        self._start_mono = time.monotonic()
        self._stale_timeout_s = max(0.1, float(stale_timeout_s))
        self._ws_transport = ws_transport

        # WebSocket health
        self._ws_connected: bool = False
        self._ws_connected_since_mono: float = 0.0
        self._ws_reconnect_count: int = 0
        self._ws_tx_frames: int = 0
        self._ws_tx_errors: int = 0
        self._ws_rx_snapshots: int = 0
        self._ws_last_error: str = ''
        self._ws_last_tx_mono: float = 0.0
        self._ws_last_rx_mono: float = 0.0
        self._ws_last_rtt_ms: Optional[float] = None
        self._ws_tx_rate_hz: float = 0.0
        self._ws_prev_tx_mono: float = 0.0

        # Bidirectional /ws/robot protocol counters & bandwidth
        self._ws_welcome_received: bool = False
        self._ws_welcome_count: int = 0
        self._ws_ack_count: int = 0
        self._ws_pong_count: int = 0
        self._ws_tx_by_type: Dict[str, int] = {}
        self._ws_rx_by_type: Dict[str, int] = {}
        self._ws_tx_bytes_total: int = 0
        self._ws_tx_window_bytes: int = 0
        self._ws_tx_window_start_mono: float = time.monotonic()
        self._ws_tx_kbps: float = 0.0

        # Physical telemetry freshness
        self._last_valid_telemetry_mono: float = 0.0
        self._invalid_feedback_count: int = 0
        self._last_pose_source: str = 'none'

        # REST endpoints
        self._rest: Dict[str, EndpointStats] = {
            'joints': EndpointStats(),
            'ai': EndpointStats(),
            'camera': EndpointStats(),
            'incident': EndpointStats(),
        }

        # Camera bandwidth metering
        self._camera_bytes_total: int = 0
        self._camera_frames_total: int = 0
        self._camera_window_bytes: int = 0
        self._camera_window_start_mono: float = time.monotonic()
        self._camera_kbps: float = 0.0
        self._camera_measured_fps: float = 0.0

        # Command server / WS command stats
        self._stop_requests: int = 0
        self._stop_confirmed: int = 0
        self._execute_requests: int = 0
        self._execute_rejected: int = 0

    def set_ws_transport(self, mode: str) -> None:
        with self._lock:
            self._ws_transport = mode

    def record_ws_connected(self) -> None:
        with self._lock:
            self._ws_connected = True
            self._ws_connected_since_mono = time.monotonic()
            self._ws_welcome_received = False
            self._ws_last_error = ''

    def record_ws_disconnected(self, error: str = '') -> None:
        with self._lock:
            self._ws_connected = False
            self._ws_welcome_received = False
            self._ws_reconnect_count += 1
            if error:
                self._ws_last_error = error

    def record_ws_tx(
        self,
        ok: bool,
        error: str = '',
        msg_type: str = 'twin_pose',
        payload_bytes: int = 0,
    ) -> None:
        now = time.monotonic()
        with self._lock:
            if ok:
                self._ws_tx_frames += 1
                self._ws_tx_by_type[msg_type] = self._ws_tx_by_type.get(msg_type, 0) + 1
                if msg_type in ('twin_pose', 'joints'):
                    if self._ws_prev_tx_mono > 0.0:
                        dt = now - self._ws_prev_tx_mono
                        if dt > 1e-4:
                            inst = 1.0 / dt
                            self._ws_tx_rate_hz = (
                                inst if self._ws_tx_rate_hz <= 0.0 else (0.85 * self._ws_tx_rate_hz + 0.15 * inst)
                            )
                    self._ws_prev_tx_mono = now
                if payload_bytes > 0:
                    self._ws_tx_bytes_total += payload_bytes
                    self._ws_tx_window_bytes += payload_bytes
                    elapsed = now - self._ws_tx_window_start_mono
                    if elapsed >= 2.0:
                        self._ws_tx_kbps = round((self._ws_tx_window_bytes / 1024.0) / elapsed, 2)
                        self._ws_tx_window_bytes = 0
                        self._ws_tx_window_start_mono = now
                self._ws_last_tx_mono = now
            else:
                self._ws_tx_errors += 1
                if error:
                    self._ws_last_error = error

    def record_ws_rx_snapshot(self) -> None:
        with self._lock:
            self._ws_rx_snapshots += 1
            self._ws_rx_by_type['snapshot'] = self._ws_rx_by_type.get('snapshot', 0) + 1
            self._ws_last_rx_mono = time.monotonic()

    def record_ws_rx_message(self, msg_type: str) -> None:
        with self._lock:
            self._ws_rx_by_type[msg_type] = self._ws_rx_by_type.get(msg_type, 0) + 1
            self._ws_last_rx_mono = time.monotonic()
            if msg_type == 'welcome':
                self._ws_welcome_received = True
                self._ws_welcome_count += 1
            elif msg_type == 'ack':
                self._ws_ack_count += 1
            elif msg_type == 'pong':
                self._ws_pong_count += 1

    def record_ws_rtt_ms(self, rtt_ms: float) -> None:
        with self._lock:
            self._ws_last_rtt_ms = round(float(rtt_ms), 2)

    def record_valid_telemetry(self, source_kind: str) -> None:
        with self._lock:
            self._last_valid_telemetry_mono = time.monotonic()
            self._last_pose_source = source_kind

    def record_invalid_feedback(self) -> None:
        with self._lock:
            self._invalid_feedback_count += 1

    def record_rest_result(
        self,
        channel: str,
        ok: bool,
        status_code: Optional[int] = None,
        error: str = '',
    ) -> None:
        with self._lock:
            st = self._rest.setdefault(channel, EndpointStats())
            st.last_status_code = status_code
            if ok:
                st.sent_ok += 1
                st.last_sent_mono = time.monotonic()
                st.last_error = ''
            else:
                st.sent_err += 1
                st.last_error = error

    def record_rest_drop(self, channel: str) -> None:
        with self._lock:
            st = self._rest.setdefault(channel, EndpointStats())
            st.dropped += 1

    def record_camera_payload(self, payload_bytes: int, measured_fps: float) -> None:
        now = time.monotonic()
        with self._lock:
            self._camera_bytes_total += payload_bytes
            self._camera_frames_total += 1
            self._camera_window_bytes += payload_bytes
            self._camera_measured_fps = round(measured_fps, 2)
            elapsed = now - self._camera_window_start_mono
            if elapsed >= 2.0:
                self._camera_kbps = round((self._camera_window_bytes / 1024.0) / elapsed, 2)
                self._camera_window_bytes = 0
                self._camera_window_start_mono = now

    def record_stop_request(self, confirmed: bool) -> None:
        with self._lock:
            self._stop_requests += 1
            if confirmed:
                self._stop_confirmed += 1

    def record_execute_request(self, rejected: bool) -> None:
        with self._lock:
            self._execute_requests += 1
            if rejected:
                self._execute_rejected += 1

    @property
    def ws_connected(self) -> bool:
        with self._lock:
            return self._ws_connected

    def is_telemetry_stale(self) -> bool:
        with self._lock:
            if self._last_valid_telemetry_mono <= 0.0:
                return True
            return (time.monotonic() - self._last_valid_telemetry_mono) > self._stale_timeout_s

    def telemetry_age_ms(self) -> Optional[float]:
        with self._lock:
            if self._last_valid_telemetry_mono <= 0.0:
                return None
            return round((time.monotonic() - self._last_valid_telemetry_mono) * 1000.0, 1)

    def snapshot(self) -> Dict[str, Any]:
        now = time.monotonic()
        with self._lock:
            age_ms = (
                round((now - self._last_valid_telemetry_mono) * 1000.0, 1)
                if self._last_valid_telemetry_mono > 0.0
                else None
            )
            stale = age_ms is None or (age_ms > self._stale_timeout_s * 1000.0)
            return {
                'uptime_s': round(now - self._start_mono, 1),
                'websocket': {
                    'transport': self._ws_transport,
                    'connected': self._ws_connected,
                    'welcome_received': self._ws_welcome_received,
                    'welcome_count': self._ws_welcome_count,
                    'ack_count': self._ws_ack_count,
                    'pong_count': self._ws_pong_count,
                    'uptime_s': round(now - self._ws_connected_since_mono, 1) if self._ws_connected else 0.0,
                    'reconnect_count': self._ws_reconnect_count,
                    'tx_frames': self._ws_tx_frames,
                    'tx_errors': self._ws_tx_errors,
                    'tx_rate_hz': round(self._ws_tx_rate_hz, 2),
                    'tx_total_kb': round(self._ws_tx_bytes_total / 1024.0, 2),
                    'tx_rate_kbps': self._ws_tx_kbps,
                    'tx_by_type': dict(self._ws_tx_by_type),
                    'rx_by_type': dict(self._ws_rx_by_type),
                    'rx_snapshots': self._ws_rx_snapshots,
                    'last_rtt_ms': self._ws_last_rtt_ms,
                    'last_error': self._ws_last_error,
                },
                'telemetry': {
                    'data_stale': stale,
                    'last_valid_age_ms': age_ms,
                    'invalid_feedback_count': self._invalid_feedback_count,
                    'last_pose_source': self._last_pose_source,
                },
                'rest': {
                    name: {
                        'sent_ok': st.sent_ok,
                        'sent_err': st.sent_err,
                        'dropped': st.dropped,
                        'last_status_code': st.last_status_code,
                        'last_error': st.last_error,
                    }
                    for name, st in self._rest.items()
                },
                'camera_bandwidth': {
                    'frames_encoded': self._camera_frames_total,
                    'total_kb': round(self._camera_bytes_total / 1024.0, 2),
                    'rate_kbps': self._camera_kbps,
                    'measured_fps': self._camera_measured_fps,
                },
                'commands': {
                    'stop_requests': self._stop_requests,
                    'stop_confirmed': self._stop_confirmed,
                    'execute_requests': self._execute_requests,
                    'execute_rejected': self._execute_rejected,
                },
            }
