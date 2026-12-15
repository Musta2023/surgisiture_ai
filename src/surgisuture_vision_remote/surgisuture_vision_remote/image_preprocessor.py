"""Deterministic image preprocessing & JPEG encoding for remote Spark inference.

Decodes ROS 2 `sensor_msgs/Image` frames without requiring cv_bridge ABI,
preserves exact pixel scale ratios if resizing is configured so Spark pixel
outputs map accurately back to the calibrated camera pixel grid, and decodes
returned base64 PNG segmentation masks / edge overlays back into mono8 arrays.
"""

from __future__ import annotations

import base64
from dataclasses import dataclass
from typing import Optional, Tuple

import cv2
import numpy as np


@dataclass(frozen=True)
class PreprocessedFrame:
    """Encoded latest RGB frame ready for transmission to NVIDIA Spark."""

    image_id: str
    seq: int
    stamp_ns: int
    rx_mono: float
    orig_width: int
    orig_height: int
    sent_width: int
    sent_height: int
    scale_x: float  # orig_x = sent_x * scale_x
    scale_y: float  # orig_y = sent_y * scale_y
    jpeg_b64: str
    encoded_bytes: int


def decode_ros_image_bytes(
    width: int,
    height: int,
    encoding: str,
    step: int,
    data: bytes,
) -> np.ndarray:
    """Decode standard ROS 2 sensor_msgs/Image encodings into BGR uint8 (or mono8)."""
    enc = encoding.lower().strip()
    buf = np.frombuffer(data, dtype=np.uint8)
    if enc in ('bgr8', 'rgb8'):
        arr = buf.reshape((height, step))[:, : width * 3].reshape((height, width, 3))
        return cv2.cvtColor(arr, cv2.COLOR_RGB2BGR) if enc == 'rgb8' else arr
    if enc in ('bgra8', 'rgba8'):
        arr = buf.reshape((height, step))[:, : width * 4].reshape((height, width, 4))
        return cv2.cvtColor(arr, cv2.COLOR_RGBA2BGR) if enc == 'rgba8' else cv2.cvtColor(arr, cv2.COLOR_BGRA2BGR)
    if enc in ('mono8', '8uc1'):
        gray = buf.reshape((height, step))[:, :width]
        return cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)
    raise ValueError(f'Unsupported ROS image encoding: {encoding!r}')


def decode_b64_png_to_mono8(
    png_b64: str,
    target_width: Optional[int] = None,
    target_height: Optional[int] = None,
) -> Optional[np.ndarray]:
    """Decode base64 PNG mask/edge payload returned by Spark into a mono8 numpy image."""
    clean = png_b64.strip()
    if clean.startswith('data:image/') and ',' in clean:
        clean = clean.split(',', 1)[1]
    raw = base64.b64decode(clean)
    arr = np.frombuffer(raw, dtype=np.uint8)
    img = cv2.imdecode(arr, cv2.IMREAD_GRAYSCALE)
    if img is None:
        return None
    if target_width and target_height and (img.shape[1] != target_width or img.shape[0] != target_height):
        img = cv2.resize(img, (int(target_width), int(target_height)), interpolation=cv2.INTER_NEAREST)
    return img


class ImagePreprocessor:
    """Encodes latest RGB frames deterministically for Spark inference."""

    def __init__(
        self,
        resize_width: int = 0,
        resize_height: int = 0,
        max_side: int = 0,
        jpeg_quality: int = 85,
    ) -> None:
        self._resize_w = max(0, int(resize_width))
        self._resize_h = max(0, int(resize_height))
        self._max_side = max(0, int(max_side))
        self._jpeg_quality = max(20, min(95, int(jpeg_quality)))

    def preprocess(
        self,
        seq: int,
        stamp_ns: int,
        rx_mono: float,
        width: int,
        height: int,
        encoding: str,
        step: int,
        data: bytes,
    ) -> PreprocessedFrame:
        bgr = decode_ros_image_bytes(width, height, encoding, step, data)
        sent_w, sent_h = width, height
        if self._resize_w > 0 and self._resize_h > 0 and (width != self._resize_w or height != self._resize_h):
            bgr = cv2.resize(bgr, (self._resize_w, self._resize_h), interpolation=cv2.INTER_AREA)
            sent_w, sent_h = self._resize_w, self._resize_h
        elif self._max_side > 0 and max(width, height) > self._max_side:
            k = float(self._max_side) / float(max(width, height))
            sent_w = max(1, int(round(width * k)))
            sent_h = max(1, int(round(height * k)))
            bgr = cv2.resize(bgr, (sent_w, sent_h), interpolation=cv2.INTER_AREA)

        ok, enc = cv2.imencode('.jpg', bgr, [int(cv2.IMWRITE_JPEG_QUALITY), self._jpeg_quality])
        if not ok:
            raise RuntimeError('Failed to JPEG-encode frame for Spark inference')

        jpeg_bytes = enc.tobytes()
        b64 = base64.b64encode(jpeg_bytes).decode('ascii')
        return PreprocessedFrame(
            image_id=f'rgb-{seq:06d}',
            seq=seq,
            stamp_ns=stamp_ns,
            rx_mono=rx_mono,
            orig_width=width,
            orig_height=height,
            sent_width=sent_w,
            sent_height=sent_h,
            scale_x=float(width) / float(sent_w),
            scale_y=float(height) / float(sent_h),
            jpeg_b64=b64,
            encoded_bytes=len(jpeg_bytes),
        )

    @staticmethod
    def map_pixel_to_original(
        x: float,
        y: float,
        frame: PreprocessedFrame,
    ) -> Tuple[float, float]:
        return float(x) * frame.scale_x, float(y) * frame.scale_y
