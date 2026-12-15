"""Non-blocking camera & segmentation frame encoder for /ws/robot and POST /api/ingest/camera.

Converts raw ROS 2 `sensor_msgs/Image` byte buffers into base64 JPEG (RGB) and
PNG (edges/mask) data URLs using OpenCV + NumPy without relying on cv_bridge ABI.

Strict honesty & frame-sync guarantees:
  - Uses actual frame resolution and real measured camera FPS.
  - Defaults to `source="rgb"` for the project's Logitech C920 RGB camera —
    NEVER falsely claims RGB images are RGB-D data.
  - When ROS `header.stamp` timestamps (`stamp_ns > 0`) are supplied on RGB and
    mask/edges, attaches mask/edges ONLY when they correspond to the same source
    frame (within `sync_tolerance_ns`, default 50 ms) so overlays never drift.
  - Encodes off the ROS 2 callback path so image compression never stalls telemetry.
"""

from __future__ import annotations

import base64
from dataclasses import dataclass
import threading
import time
from typing import Optional, Tuple

import cv2
import numpy as np

from surgisuture_dashboard_bridge.schemas import CameraIngestPayload, CameraResolution


@dataclass
class RawImageSnapshot:
    width: int
    height: int
    encoding: str
    step: int
    data: bytes
    rx_mono: float
    stamp_ns: int = 0


def decode_ros_image_to_bgr(snap: RawImageSnapshot) -> np.ndarray:
    """Decode standard ROS 2 sensor_msgs/Image encodings into an OpenCV uint8 array."""
    enc = snap.encoding.lower().strip()
    buf = np.frombuffer(snap.data, dtype=np.uint8)

    if enc in ('bgr8', 'rgb8'):
        row_elems = snap.step
        arr = buf.reshape((snap.height, row_elems))[:, : snap.width * 3].reshape((snap.height, snap.width, 3))
        if enc == 'rgb8':
            return cv2.cvtColor(arr, cv2.COLOR_RGB2BGR)
        return arr

    if enc in ('bgra8', 'rgba8'):
        arr = buf.reshape((snap.height, snap.step))[:, : snap.width * 4].reshape((snap.height, snap.width, 4))
        if enc == 'rgba8':
            return cv2.cvtColor(arr, cv2.COLOR_RGBA2BGR)
        return cv2.cvtColor(arr, cv2.COLOR_BGRA2BGR)

    if enc in ('mono8', '8uc1'):
        return buf.reshape((snap.height, snap.step))[:, : snap.width]

    raise ValueError(f'Unsupported ROS Image encoding: {snap.encoding!r}')


def encode_jpeg_data_url(image: np.ndarray, quality: int = 75) -> Tuple[str, int]:
    """Encode image as JPEG base64 data URL and return (data_url, encoded_char_bytes)."""
    q = max(10, min(95, int(quality)))
    ok, encoded = cv2.imencode('.jpg', image, [int(cv2.IMWRITE_JPEG_QUALITY), q])
    if not ok:
        raise RuntimeError('OpenCV JPEG encoding failed')
    b64 = base64.b64encode(encoded.tobytes()).decode('ascii')
    url = f'data:image/jpeg;base64,{b64}'
    return url, len(url.encode('ascii'))


def encode_png_data_url(image: np.ndarray) -> Tuple[str, int]:
    """Encode mask or edge map as lossless PNG base64 data URL."""
    ok, encoded = cv2.imencode('.png', image)
    if not ok:
        raise RuntimeError('OpenCV PNG encoding failed')
    b64 = base64.b64encode(encoded.tobytes()).decode('ascii')
    url = f'data:image/png;base64,{b64}'
    return url, len(url.encode('ascii'))


class CameraFrameBuffer:
    """Thread-safe latest-frame cache & FPS/bandwidth meter with frame-stamp alignment."""

    def __init__(
        self,
        source: str = 'rgb',
        calibration_id: str = 'uncalibrated',
        calibration_state: str = 'Non calibrée',
        jpeg_quality: int = 75,
        max_aux_age_s: float = 2.0,
        sync_tolerance_ns: int = 50_000_000,
    ) -> None:
        self._lock = threading.Lock()
        self._source = source
        self._calibration_id = calibration_id
        self._calibration_state = calibration_state
        self._jpeg_quality = jpeg_quality
        self._max_aux_age_s = max_aux_age_s
        self._sync_tolerance_ns = max(0, int(sync_tolerance_ns))

        self._rgb: Optional[RawImageSnapshot] = None
        self._edges: Optional[RawImageSnapshot] = None
        self._mask: Optional[RawImageSnapshot] = None
        self._rgb_seq: int = 0
        self._last_encoded_seq: int = -1
        self._prev_rgb_mono: float = 0.0
        self._measured_fps: float = 0.0

    def update_rgb(
        self,
        width: int,
        height: int,
        encoding: str,
        step: int,
        data: bytes,
        stamp_ns: int = 0,
    ) -> None:
        now = time.monotonic()
        with self._lock:
            if self._prev_rgb_mono > 0.0:
                dt = now - self._prev_rgb_mono
                if dt > 1e-4:
                    inst = 1.0 / dt
                    self._measured_fps = inst if self._measured_fps <= 0.0 else (0.85 * self._measured_fps + 0.15 * inst)
            self._prev_rgb_mono = now
            self._rgb_seq += 1
            self._rgb = RawImageSnapshot(
                width=width, height=height, encoding=encoding, step=step, data=data, rx_mono=now, stamp_ns=stamp_ns
            )

    def update_edges(
        self,
        width: int,
        height: int,
        encoding: str,
        step: int,
        data: bytes,
        stamp_ns: int = 0,
    ) -> None:
        now = time.monotonic()
        with self._lock:
            self._edges = RawImageSnapshot(
                width=width, height=height, encoding=encoding, step=step, data=data, rx_mono=now, stamp_ns=stamp_ns
            )

    def update_mask(
        self,
        width: int,
        height: int,
        encoding: str,
        step: int,
        data: bytes,
        stamp_ns: int = 0,
    ) -> None:
        now = time.monotonic()
        with self._lock:
            self._mask = RawImageSnapshot(
                width=width, height=height, encoding=encoding, step=step, data=data, rx_mono=now, stamp_ns=stamp_ns
            )

    def _aux_matches_rgb(
        self,
        rgb: RawImageSnapshot,
        aux: Optional[RawImageSnapshot],
        now_mono: float,
    ) -> Optional[RawImageSnapshot]:
        if aux is None:
            return None
        if (now_mono - aux.rx_mono) > self._max_aux_age_s:
            return None
        # When both RGB and aux carry ROS timestamps, require same source frame within tolerance
        if rgb.stamp_ns > 0 and aux.stamp_ns > 0:
            if abs(rgb.stamp_ns - aux.stamp_ns) > self._sync_tolerance_ns:
                return None
        return aux

    def build_latest_payload(self) -> Optional[Tuple[CameraIngestPayload, int, float]]:
        """Encode the newest unencoded RGB frame (+ same-frame optional edges/mask) off callback thread.

        Returns `(CameraIngestPayload, approx_bytes, measured_fps)` or None if no new RGB frame exists.
        """
        with self._lock:
            if self._rgb is None or self._rgb_seq == self._last_encoded_seq:
                return None
            rgb_snap = self._rgb
            seq = self._rgb_seq
            self._last_encoded_seq = seq
            fps = self._measured_fps
            now = time.monotonic()
            edges_snap = self._aux_matches_rgb(rgb_snap, self._edges, now)
            mask_snap = self._aux_matches_rgb(rgb_snap, self._mask, now)

        rgb_img = decode_ros_image_to_bgr(rgb_snap)
        rgb_url, total_bytes = encode_jpeg_data_url(rgb_img, quality=self._jpeg_quality)

        edges_url: Optional[str] = None
        if edges_snap is not None:
            edges_img = decode_ros_image_to_bgr(edges_snap)
            edges_url, e_bytes = encode_png_data_url(edges_img)
            total_bytes += e_bytes

        mask_url: Optional[str] = None
        if mask_snap is not None:
            mask_img = decode_ros_image_to_bgr(mask_snap)
            mask_url, m_bytes = encode_png_data_url(mask_img)
            total_bytes += m_bytes

        payload = CameraIngestPayload(
            source=self._source,
            image_ref=f'frame-{self._source}-{seq:06d}',
            calibration_id=self._calibration_id,
            calibration_state=self._calibration_state,
            fps=round(fps, 2) if fps > 0.0 else None,
            resolution=CameraResolution(w=rgb_snap.width, h=rgb_snap.height),
            rgb_data_url=rgb_url,
            edges_data_url=edges_url,
            mask_data_url=mask_url,
        )
        return payload, total_bytes, fps
