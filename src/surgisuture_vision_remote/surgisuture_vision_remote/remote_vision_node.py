#!/usr/bin/env python3
"""Main ROS 2 Jazzy node for remote Vision AI inference on NVIDIA Spark over Tailscale.

Pipeline (jetson_rgb mode):
  Logitech C920 RGB (/camera/image_raw)
    -> Latest-frame ImagePreprocessor (off-callback worker)
    -> Tailscale HTTP POST /predict on NVIDIA Spark (5 Hz, bounded concurrency)
    -> ObservationValidator + RGBPlaneCoordinateTransformer (calibrated ray-plane + TF2)
    -> /vision/ai_observation (std_msgs/String JSON -> consumed by existing Dashboard Bridge!)
    -> /vision/mask_image & /vision/edges_image (sensor_msgs/Image mono8, exact source stamp!)
    -> /vision/target_points (surgisuture_interfaces/SuturingPointPair, operator_approved=False)

Strict safety & isolation invariants:
  - Runs all Spark network I/O and image compression in a dedicated background asyncio thread.
  - NEVER runs neural-network inference locally on Jetson.
  - NEVER fabricates depth, confidence, calibration, or accessibility.
  - NEVER enables autonomous physical motion from Vision AI observations.
  - Immediately invalidates Vision AI observations (`valid=false, pairs=[]`) if Spark disconnects.
"""

from __future__ import annotations

import asyncio
import base64
from dataclasses import dataclass
import json
import logging
import os
import threading
import time
from typing import Any, Dict, List, Optional

import cv2
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String
from surgisuture_interfaces.msg import SuturingPointPair
import tf2_ros

from surgisuture_vision_remote.coordinate_transformer import (
    CameraCalibrationModel,
    RGBPlaneCoordinateTransformer,
    SupportPlaneGeometry,
    load_camera_calibration_yaml,
    quaternion_translation_to_matrix,
)
from surgisuture_vision_remote.image_preprocessor import (
    ImagePreprocessor,
    decode_b64_png_to_mono8,
)
from surgisuture_vision_remote.inference_schemas import SparkPredictResponse
from surgisuture_vision_remote.observation_validator import (
    ObservationValidator,
    ValidatedObservationResult,
)
from surgisuture_vision_remote.spark_inference_client import SparkInferenceClient
from surgisuture_vision_remote.vision_health_monitor import VisionHealthMonitor

logger = logging.getLogger(__name__)


@dataclass
class _RawCameraMsg:
    seq: int
    stamp_msg: Any
    stamp_ns: int
    rx_mono: float
    width: int
    height: int
    encoding: str
    step: int
    data: bytes


class RemoteVisionNode(Node):
    """Decoupled ROS 2 node streaming latest RGB frames to NVIDIA Spark and publishing validated observations."""

    def __init__(self, **kwargs) -> None:
        super().__init__('surgisuture_remote_vision', **kwargs)
        self._declare_parameters()

        # Merge env overrides over ROS 2 parameters
        self._spark_base_url = (
            os.environ.get('SPARK_BASE_URL') or str(self.get_parameter('spark_base_url').value)
        ).rstrip('/')
        self._spark_protocol = (
            os.environ.get('SPARK_PROTOCOL') or str(self.get_parameter('spark_protocol').value)
        ).strip().lower()
        self._spark_session_token = (
            os.environ.get('SPARK_SESSION_TOKEN') or str(self.get_parameter('spark_session_token').value)
        ).strip()
        self._spark_predict_path = (
            os.environ.get('SPARK_PREDICT_PATH') or str(self.get_parameter('spark_predict_path').value)
        )
        self._spark_health_path = str(self.get_parameter('spark_health_path').value)
        self._spark_model_info_path = str(self.get_parameter('spark_model_info_path').value)
        self._spark_token = (
            os.environ.get('SPARK_API_TOKEN') or str(self.get_parameter('spark_api_token').value)
        ).strip()
        self._spark_timeout_s = float(
            os.environ.get('SPARK_TIMEOUT_S') or self.get_parameter('spark_timeout_s').value
        )
        self._spark_health_poll_s = float(self.get_parameter('spark_health_poll_s').value)

        self._acq_mode = (
            os.environ.get('CAMERA_ACQUISITION_MODE')
            or str(self.get_parameter('camera_acquisition_mode').value)
        ).strip().lower()
        self._spark_stream_url = (
            os.environ.get('SPARK_OBSERVATION_STREAM_URL')
            or str(self.get_parameter('spark_observation_stream_url').value)
        ).strip()

        self._inference_hz = max(
            0.2,
            min(
                20.0,
                float(os.environ.get('INFERENCE_RATE_HZ') or self.get_parameter('inference_rate_hz').value),
            ),
        )
        self._max_frame_age_s = float(self.get_parameter('max_frame_age_s').value)
        self._max_obs_age_s = float(self.get_parameter('max_observation_age_s').value)
        self._invalidate_on_offline = bool(self.get_parameter('invalidate_on_spark_offline').value)
        require_conf_env = os.environ.get('REQUIRE_MODEL_CONFIDENCE')
        require_conf = (
            require_conf_env.strip().lower() in ('1', 'true', 'yes')
            if require_conf_env is not None
            else bool(self.get_parameter('require_confidence').value)
        )

        cal_file = (
            os.environ.get('CAMERA_CALIBRATION_FILE')
            or str(self.get_parameter('camera_calibration_file').value)
        ).strip()
        cal_model = load_camera_calibration_yaml(cal_file) if cal_file else CameraCalibrationModel()
        env_cal_valid = os.environ.get('CALIBRATION_VALIDATED')
        if env_cal_valid is not None:
            cal_model.calibration_validated = env_cal_valid.strip().lower() in ('1', 'true', 'yes')
        elif not cal_file:
            cal_model.calibration_validated = bool(self.get_parameter('calibration_validated').value)

        plane = SupportPlaneGeometry(
            plane_z_m=float(self.get_parameter('support_plane_z_m').value),
            pad_half_x_m=float(self.get_parameter('support_pad_half_x_m').value),
            pad_half_y_m=float(self.get_parameter('support_pad_half_y_m').value),
            target_pair_spacing_mm=float(self.get_parameter('target_pair_spacing_mm').value),
            min_pair_spacing_mm=float(self.get_parameter('min_pair_spacing_mm').value),
            max_pair_spacing_mm=float(self.get_parameter('max_pair_spacing_mm').value),
            min_margin_to_edge_mm=float(self.get_parameter('min_margin_to_edge_mm').value),
        )

        # TF2 buffer & listener for support -> base_link transformation
        self._tf_buffer = tf2_ros.Buffer()
        self._tf_listener = tf2_ros.TransformListener(self._tf_buffer, self)

        self._support_frame = str(self.get_parameter('support_frame_id').value)
        self._base_frame = str(self.get_parameter('robot_base_frame_id').value)
        self._transformer = RGBPlaneCoordinateTransformer(
            calibration=cal_model,
            plane=plane,
            support_frame_id=self._support_frame,
            robot_base_frame_id=self._base_frame,
            require_tf_to_base_link=bool(self.get_parameter('require_tf_to_base_link').value),
            tf_lookup_fn=self._lookup_tf_matrix,
        )
        self._validator = ObservationValidator(
            transformer=self._transformer,
            min_confidence=float(self.get_parameter('min_confidence').value),
            max_observation_age_s=self._max_obs_age_s,
            require_confidence=require_conf,
        )
        self._preprocessor = ImagePreprocessor(
            resize_width=int(self.get_parameter('resize_width').value),
            resize_height=int(self.get_parameter('resize_height').value),
            max_side=int(self.get_parameter('max_side_px').value),
            jpeg_quality=int(os.environ.get('JPEG_QUALITY') or self.get_parameter('jpeg_quality').value),
        )
        self._health = VisionHealthMonitor()
        self._spark_client = SparkInferenceClient(
            base_url=self._spark_base_url,
            protocol=self._spark_protocol,
            predict_path=self._spark_predict_path,
            health_path=self._spark_health_path,
            model_info_path=self._spark_model_info_path,
            session_token=self._spark_session_token,
            api_token=self._spark_token,
            timeout_s=self._spark_timeout_s,
            max_in_flight=1,
        )

        # Latest-frame buffer (O(1) replacement in ROS callback)
        self._frame_lock = threading.Lock()
        self._latest_frame: Optional[_RawCameraMsg] = None
        self._rx_seq: int = 0
        self._last_sent_seq: int = 0
        self._offline_invalidation_emitted: bool = False
        self._offline_seq: int = 0

        # QoS: RELIABLE depth=1 for output images works with BOTH RELIABLE (RViz2) & BEST_EFFORT (Bridge) subscribers
        cam_sub_qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        img_pub_qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1, reliability=ReliabilityPolicy.RELIABLE)
        status_qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=10, reliability=ReliabilityPolicy.RELIABLE)

        # Publishers (reuse existing Dashboard Bridge & surgisuture_interfaces topics!)
        self._obs_pub = self.create_publisher(
            String, str(self.get_parameter('vision_observation_topic').value), status_qos
        )
        self._mask_pub = self.create_publisher(
            Image, str(self.get_parameter('vision_mask_topic').value), img_pub_qos
        )
        self._edges_pub = self.create_publisher(
            Image, str(self.get_parameter('vision_edges_topic').value), img_pub_qos
        )
        self._pair_pub = self.create_publisher(
            SuturingPointPair, str(self.get_parameter('vision_target_points_topic').value), status_qos
        )
        self._overlay_pub = self.create_publisher(Image, '/vision/prediction_overlay', img_pub_qos)
        self._raw_points_pub = self.create_publisher(String, '/vision/spark_raw_points', status_qos)
        self._health_pub = self.create_publisher(String, '/surgisuture_vision_remote/health', status_qos)
        self._diag_pub = self.create_publisher(DiagnosticArray, '/diagnostics', status_qos)

        # Subscriptions
        if self._acq_mode == 'jetson_rgb':
            self.create_subscription(
                Image, str(self.get_parameter('camera_rgb_topic').value), self._on_camera_rgb, cam_sub_qos
            )
            self.create_subscription(
                CameraInfo, str(self.get_parameter('camera_info_topic').value), self._on_camera_info, status_qos
            )

        self.create_timer(1.0, self._publish_health_diagnostics)

        # Background asyncio network thread (100% isolated from ROS 2 spin & control loop)
        self._net_loop: Optional[asyncio.AbstractEventLoop] = None
        self._net_stop_event: Optional[asyncio.Event] = None
        self._net_thread = threading.Thread(
            target=self._run_network_thread,
            name='remote_vision_net',
            daemon=True,
        )
        self._net_thread.start()

        self.get_logger().info(
            f'RemoteVisionNode started | mode={self._acq_mode} | spark={self._spark_base_url} | '
            f'rate={self._inference_hz:.1f} Hz | cal_validated={cal_model.calibration_validated}'
        )

    def _declare_parameters(self) -> None:
        self.declare_parameter('spark_base_url', 'http://100.75.244.79:8100')
        self.declare_parameter('spark_protocol', 'fastapi_predict')
        self.declare_parameter('spark_session_token', '')
        self.declare_parameter('spark_predict_path', '/predict')
        self.declare_parameter('spark_health_path', '/health')
        self.declare_parameter('spark_model_info_path', '/model/info')
        self.declare_parameter('spark_api_token', '')
        self.declare_parameter('spark_timeout_s', 3.0)
        self.declare_parameter('spark_health_poll_s', 5.0)
        self.declare_parameter('camera_acquisition_mode', 'jetson_rgb')
        self.declare_parameter('spark_observation_stream_url', '')
        self.declare_parameter('inference_rate_hz', 5.0)
        self.declare_parameter('max_frame_age_s', 0.75)
        self.declare_parameter('max_observation_age_s', 1.5)
        self.declare_parameter('invalidate_on_spark_offline', True)
        self.declare_parameter('require_confidence', True)
        self.declare_parameter('resize_width', 0)
        self.declare_parameter('resize_height', 0)
        self.declare_parameter('max_side_px', 0)
        self.declare_parameter('jpeg_quality', 85)
        self.declare_parameter('camera_rgb_topic', '/camera/image_raw')
        self.declare_parameter('camera_info_topic', '/camera/camera_info')
        self.declare_parameter('vision_observation_topic', '/vision/ai_observation')
        self.declare_parameter('vision_mask_topic', '/vision/mask_image')
        self.declare_parameter('vision_edges_topic', '/vision/edges_image')
        self.declare_parameter('vision_target_points_topic', '/vision/target_points')
        self.declare_parameter('camera_calibration_file', '')
        self.declare_parameter('calibration_validated', False)
        self.declare_parameter('camera_frame_id', 'camera_optical_frame')
        self.declare_parameter('support_frame_id', 'support')
        self.declare_parameter('robot_base_frame_id', 'base_link')
        self.declare_parameter('require_tf_to_base_link', True)
        self.declare_parameter('support_plane_z_m', 0.0)
        self.declare_parameter('support_pad_half_x_m', 0.083)
        self.declare_parameter('support_pad_half_y_m', 0.059)
        self.declare_parameter('min_confidence', 0.5)
        self.declare_parameter('min_pair_spacing_mm', 2.0)
        self.declare_parameter('max_pair_spacing_mm', 30.0)
        self.declare_parameter('target_pair_spacing_mm', 10.0)
        self.declare_parameter('min_margin_to_edge_mm', 1.5)
        self.declare_parameter('allow_autonomous_motion', False)

    def _lookup_tf_matrix(self, target_frame: str, source_frame: str) -> Optional[np.ndarray]:
        try:
            tf_stamped = self._tf_buffer.lookup_transform(
                target_frame, source_frame, rclpy.time.Time()
            )
            t = tf_stamped.transform.translation
            q = tf_stamped.transform.rotation
            return quaternion_translation_to_matrix(t.x, t.y, t.z, q.x, q.y, q.z, q.w)
        except Exception:
            return None

    # -------------------------------------------------------------------------
    # ROS 2 Callbacks (O(1), strictly non-blocking)
    # -------------------------------------------------------------------------
    def _on_camera_rgb(self, msg: Image) -> None:
        now = time.monotonic()
        stamp_ns = int(msg.header.stamp.sec) * 1_000_000_000 + int(msg.header.stamp.nanosec)
        with self._frame_lock:
            self._rx_seq += 1
            if self._latest_frame is not None and self._latest_frame.seq > self._last_sent_seq:
                self._health.record_backpressure_skip()
            self._latest_frame = _RawCameraMsg(
                seq=self._rx_seq,
                stamp_msg=msg.header.stamp,
                stamp_ns=stamp_ns,
                rx_mono=now,
                width=msg.width,
                height=msg.height,
                encoding=msg.encoding,
                step=msg.step,
                data=bytes(msg.data),
            )

    def _on_camera_info(self, msg: CameraInfo) -> None:
        self._transformer.update_intrinsics_from_camera_info(
            msg.width, msg.height, list(msg.k), list(msg.d)
        )

    def _publish_mono8_image(self, pub: Any, img: np.ndarray, stamp_msg: Any, frame_id: str) -> None:
        ros_img = Image()
        ros_img.header.stamp = stamp_msg
        ros_img.header.frame_id = frame_id
        ros_img.height = int(img.shape[0])
        ros_img.width = int(img.shape[1])
        ros_img.encoding = 'mono8'
        ros_img.is_bigendian = 0
        ros_img.step = int(img.shape[1])
        ros_img.data = img.tobytes()
        pub.publish(ros_img)

    def _publish_validated_result(
        self,
        res: ValidatedObservationResult,
        spark_resp: Optional[SparkPredictResponse] = None,
        source_raw: Optional[_RawCameraMsg] = None,
    ) -> None:
        if res.stale_or_out_of_order:
            self._health.record_stale_or_ooo_drop()
            return

        # 1. Publish exact Dashboard-compatible observation on /vision/ai_observation
        obs_msg = String()
        obs_msg.data = json.dumps(res.dashboard_payload)
        self._obs_pub.publish(obs_msg)

        # 2. Publish frame-synchronized mask, edges & live Spark overlay with EXACT source RGB stamp
        if spark_resp is not None:
            cam_frame = str(self.get_parameter('camera_frame_id').value)
            stamp_msg = source_raw.stamp_msg if source_raw is not None else self.get_clock().now().to_msg()
            if source_raw is not None:
                if spark_resp.mask_png_b64:
                    mask = decode_b64_png_to_mono8(spark_resp.mask_png_b64, source_raw.width, source_raw.height)
                    if mask is not None:
                        self._publish_mono8_image(self._mask_pub, mask, stamp_msg, cam_frame)
                if spark_resp.edges_png_b64:
                    edges = decode_b64_png_to_mono8(spark_resp.edges_png_b64, source_raw.width, source_raw.height)
                    if edges is not None:
                        self._publish_mono8_image(self._edges_pub, edges, stamp_msg, cam_frame)
            if spark_resp.overlay_jpeg_b64:
                try:
                    raw_jpg = base64.b64decode(spark_resp.overlay_jpeg_b64)
                    bgr = cv2.imdecode(np.frombuffer(raw_jpg, dtype=np.uint8), cv2.IMREAD_COLOR)
                    if bgr is not None:
                        ov_msg = Image()
                        ov_msg.header.stamp = stamp_msg
                        ov_msg.header.frame_id = cam_frame
                        ov_msg.height, ov_msg.width = int(bgr.shape[0]), int(bgr.shape[1])
                        ov_msg.encoding = 'bgr8'
                        ov_msg.is_bigendian = 0
                        ov_msg.step = int(bgr.shape[1] * 3)
                        ov_msg.data = bgr.tobytes()
                        self._overlay_pub.publish(ov_msg)
                except Exception:
                    pass
            # Publish exact raw Spark X-Points telemetry (needle_center, needle_pixels, thread_pixels, pairs)
            raw_pt_msg = String()
            raw_pt_msg.data = json.dumps({
                'obs_key': spark_resp.obs_key,
                'model': spark_resp.model_name,
                'inference_ms': spark_resp.inference_ms,
                'width': spark_resp.frame_width,
                'height': spark_resp.frame_height,
                'needle_center': spark_resp.needle_center.model_dump() if spark_resp.needle_center else None,
                'needle_pixels': spark_resp.needle_pixels,
                'thread_pixels': spark_resp.thread_pixels,
                'pairs': [p.model_dump() for p in spark_resp.pairs],
            })
            self._raw_points_pub.publish(raw_pt_msg)

        # 3. Publish validated separate 3D entry & exit pairs onto /vision/target_points (NEVER auto-approved!)
        if res.valid and res.pairs_3d:
            now_stamp = source_raw.stamp_msg if source_raw is not None else self.get_clock().now().to_msg()
            for pair in res.pairs_3d:
                if not pair.admissible:
                    continue
                msg = SuturingPointPair()
                msg.header.stamp = now_stamp
                if pair.entry_base_m is not None and pair.exit_base_m is not None:
                    msg.header.frame_id = self._base_frame
                    msg.entry_point.x, msg.entry_point.y, msg.entry_point.z = pair.entry_base_m
                    msg.exit_point.x, msg.exit_point.y, msg.exit_point.z = pair.exit_base_m
                else:
                    msg.header.frame_id = self._support_frame
                    msg.entry_point.x, msg.entry_point.y, msg.entry_point.z = pair.entry_support_m
                    msg.exit_point.x, msg.exit_point.y, msg.exit_point.z = pair.exit_support_m
                msg.pair_index = int(pair.stitch_id)
                msg.surface_normal.z = 1.0
                msg.confidence = float(res.dashboard_payload.get('confidence', 0.0))
                msg.operator_approved = False  # Strictly requires explicit operator confirmation!
                self._pair_pub.publish(msg)

    # -------------------------------------------------------------------------
    # Background Asyncio Network Thread
    # -------------------------------------------------------------------------
    def _run_network_thread(self) -> None:
        loop = asyncio.new_event_loop()
        asyncio.set_event_loop(loop)
        self._net_loop = loop
        try:
            loop.run_until_complete(self._network_main())
        except Exception as exc:
            self.get_logger().error(f'RemoteVisionNode network loop error: {exc}')
        finally:
            loop.close()

    async def _network_main(self) -> None:
        self._net_stop_event = asyncio.Event()
        await self._spark_client.start()
        try:
            tasks = [
                asyncio.create_task(self._health_poll_loop(), name='spark_health_poll'),
                asyncio.create_task(self._inference_loop(), name='spark_inference_loop'),
            ]
            await asyncio.gather(*tasks)
        except asyncio.CancelledError:
            pass
        finally:
            await self._spark_client.close()

    async def _health_poll_loop(self) -> None:
        assert self._net_stop_event is not None
        while not self._net_stop_event.is_set():
            health_res, err = await self._spark_client.check_health()
            if health_res is not None:
                info_res, _ = await self._spark_client.get_model_info()
                self._health.record_spark_health(
                    reachable=True,
                    model_loaded=health_res.model_loaded,
                    model_name=info_res.model_name if info_res else None,
                    model_version=info_res.model_version if info_res else None,
                )
            else:
                self._health.record_spark_health(reachable=False, error=err or 'unreachable')
            try:
                await asyncio.wait_for(self._net_stop_event.wait(), timeout=max(1.0, self._spark_health_poll_s))
            except asyncio.TimeoutError:
                pass

    async def _inference_loop(self) -> None:
        assert self._net_stop_event is not None
        period_s = 1.0 / self._inference_hz

        while not self._net_stop_event.is_set():
            t_tick = time.monotonic()

            if self._acq_mode == 'jetson_rgb':
                await self._step_jetson_rgb_inference()
            elif self._acq_mode == 'spark_stream' or self._spark_protocol == 'spark_phone_poll':
                await self._step_spark_phone_poll()

            elapsed = time.monotonic() - t_tick
            sleep_s = max(0.005, period_s - elapsed)
            try:
                await asyncio.wait_for(self._net_stop_event.wait(), timeout=sleep_s)
            except asyncio.TimeoutError:
                pass

    async def _step_spark_phone_poll(self) -> None:
        """Poll Spark's existing `/result/{phone_token}` when Spark acquires frames from a phone camera."""
        spark_resp, rtt_ms, err = await self._spark_client.poll_phone_result()
        if spark_resp is None:
            self._health.record_inference_error(err or 'spark_phone_poll_failed')
            if self._invalidate_on_offline and not self._offline_invalidation_emitted:
                self._offline_invalidation_emitted = True
                self._offline_seq += 1
                inv = self._validator.build_spark_unavailable_observation(
                    reason=err or 'spark_phone_unavailable',
                    seq=self._offline_seq,
                )
                self._publish_validated_result(inv)
            return

        self._offline_invalidation_emitted = False
        validated = self._validator.validate_and_transform(spark_resp, source_frame=None)
        rx_bytes = len(base64.b64decode(spark_resp.overlay_jpeg_b64)) if spark_resp.overlay_jpeg_b64 else 0
        self._health.record_inference_success(
            rtt_ms=rtt_ms,
            spark_inference_ms=spark_resp.inference_ms,
            tx_bytes=rx_bytes,
            obs_valid=validated.valid,
        )
        self._publish_validated_result(validated, spark_resp=spark_resp, source_raw=None)

    async def _step_jetson_rgb_inference(self) -> None:
        with self._frame_lock:
            raw = self._latest_frame
            if raw is None or raw.seq <= self._last_sent_seq:
                return
            if (time.monotonic() - raw.rx_mono) > self._max_frame_age_s:
                return
            self._last_sent_seq = raw.seq

        try:
            prep = await asyncio.to_thread(
                self._preprocessor.preprocess,
                raw.seq,
                raw.stamp_ns,
                raw.rx_mono,
                raw.width,
                raw.height,
                raw.encoding,
                raw.step,
                raw.data,
            )
        except Exception as exc:
            self.get_logger().warn(f'Image preprocess error: {exc}', throttle_duration_sec=5.0)
            return

        spark_resp, rtt_ms, err = await self._spark_client.predict(prep)
        if spark_resp is None:
            self._health.record_inference_error(err or 'spark_predict_failed')
            if self._invalidate_on_offline and not self._offline_invalidation_emitted:
                self._offline_invalidation_emitted = True
                self._offline_seq += 1
                inv = self._validator.build_spark_unavailable_observation(
                    reason='spark_unavailable',
                    seq=self._offline_seq,
                )
                self._publish_validated_result(inv)
                self.get_logger().warn(
                    f'NVIDIA Spark unavailable ({err}); invalidated Vision AI observations.'
                )
            return

        self._offline_invalidation_emitted = False
        validated = self._validator.validate_and_transform(spark_resp, source_frame=prep)
        self._health.record_inference_success(
            rtt_ms=rtt_ms,
            spark_inference_ms=spark_resp.inference_ms,
            tx_bytes=prep.encoded_bytes,
            obs_valid=validated.valid,
        )
        self._publish_validated_result(validated, spark_resp=spark_resp, source_raw=raw)

    def _publish_health_diagnostics(self) -> None:
        snap = self._health.snapshot()
        hmsg = String()
        hmsg.data = json.dumps(snap)
        self._health_pub.publish(hmsg)

        diag = DiagnosticArray()
        diag.header.stamp = self.get_clock().now().to_msg()
        st = DiagnosticStatus()
        st.name = 'surgisuture_vision_remote: spark_inference'
        st.hardware_id = self._spark_base_url
        if snap['spark']['reachable'] and snap['spark']['model_loaded']:
            st.level = DiagnosticStatus.OK
            st.message = (
                f'Spark reachable ({snap["spark"]["model_name"]}) @ '
                f'{snap["inference"]["rate_hz"]:.1f} Hz, RTT={snap["inference"]["last_rtt_ms"]} ms'
            )
        else:
            st.level = DiagnosticStatus.WARN
            st.message = f'Spark unavailable ({snap["spark"]["last_error"] or "not connected"})'
        st.values = [
            KeyValue(key='spark_reachable', value=str(snap['spark']['reachable'])),
            KeyValue(key='model_loaded', value=str(snap['spark']['model_loaded'])),
            KeyValue(key='inference_rate_hz', value=str(snap['inference']['rate_hz'])),
            KeyValue(key='last_rtt_ms', value=str(snap['inference']['last_rtt_ms'])),
            KeyValue(key='last_spark_inference_ms', value=str(snap['inference']['last_spark_inference_ms'])),
            KeyValue(key='tx_rate_kbps', value=str(snap['bandwidth']['tx_rate_kbps'])),
            KeyValue(key='calibration_validated', value=str(self._transformer.calibration.calibration_validated)),
        ]
        diag.status.append(st)
        self._diag_pub.publish(diag)

    def destroy_node(self) -> None:
        if self._net_loop is not None and not self._net_loop.is_closed() and self._net_stop_event is not None:
            self._net_loop.call_soon_threadsafe(self._net_stop_event.set)
        if self._net_thread.is_alive():
            self._net_thread.join(timeout=3.0)
        super().destroy_node()


def main(args: Optional[List[str]] = None) -> None:
    logging.basicConfig(level=logging.INFO, format='[%(levelname)s] [%(name)s] %(message)s')
    rclpy.init(args=args)
    node = RemoteVisionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
