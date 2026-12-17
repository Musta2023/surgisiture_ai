"""Calibrated RGB pixel-to-metric plane intersection & TF2 coordinate transformer.

Strict physical honesty invariants (Section 11):
  - The current physical camera is RGB (Logitech C920), NOT RGB-D.
  - NEVER fabricates depth measurements.
  - Projects undistorted pinhole camera rays onto the known calibrated silicone
    support plane (`z = support_plane_z_m` in `support` frame).
  - Computes SEPARATE 3D entry (`E`) and exit (`X`) coordinates in `support` frame
    AND transforms both into `base_link` via TF2 (`T_base_support`).
  - Explicitly rejects targets whenever calibration is unvalidated, rays fail to
    intersect in front of the camera, points fall outside silicone pad bounds,
    or the required TF2 transform into `base_link` is unavailable.
"""

from __future__ import annotations

from dataclasses import dataclass, field
import math
import os
from typing import Callable, List, Optional, Sequence, Tuple

import cv2
import numpy as np
import yaml

from surgisuture_vision_remote.inference_schemas import PixelCoord, PixelSuturePair, TransformedSuturePair3D


@dataclass
class CameraCalibrationModel:
    """Validated RGB pinhole intrinsics + camera-to-support extrinsic transform."""

    calibration_id: str = 'uncalibrated'
    calibration_validated: bool = False
    image_width: int = 640
    image_height: int = 480
    camera_matrix: Optional[np.ndarray] = None        # 3x3 float64 K
    dist_coeffs: Optional[np.ndarray] = None          # (5,) float64 D
    T_support_camera: Optional[np.ndarray] = None     # 4x4 float64 homogeneous transform

    def is_usable(self) -> bool:
        if not self.calibration_validated:
            return False
        if self.camera_matrix is None or self.camera_matrix.shape != (3, 3):
            return False
        if self.T_support_camera is None or self.T_support_camera.shape != (4, 4):
            return False
        if not (np.all(np.isfinite(self.camera_matrix)) and np.all(np.isfinite(self.T_support_camera))):
            return False
        return float(self.camera_matrix[0, 0]) > 1.0 and float(self.camera_matrix[1, 1]) > 1.0


@dataclass
class SupportPlaneGeometry:
    """Known planar geometry of the silicone suturing pad in `support` frame
    plus exact 4-DOF kinematic reachability and coupled-pitch constraints."""

    plane_z_m: float = 0.0
    pad_half_x_m: float = 0.083   # 165.56 mm / 2
    pad_half_y_m: float = 0.059   # 116.75 mm / 2
    target_pair_spacing_mm: float = 10.0
    min_pair_spacing_mm: float = 2.0
    max_pair_spacing_mm: float = 30.0
    min_margin_to_edge_mm: float = 1.5
    # 4-DOF surgical workspace bounds in base_link (meters) — max reach = 399.3 mm (vs 570.8 mm in 6-DOF)
    base_reachable_min_xyz_m: Tuple[float, float, float] = (0.095, -0.35, 0.02)
    base_reachable_max_xyz_m: Tuple[float, float, float] = (0.395, 0.35, 0.35)
    # Exact 4-DOF analytical kinematic reachability & coupled-pitch verification
    use_4dof_kinematic_check: bool = True
    j6_adapter_length_m: float = 0.0
    min_coupled_pitch_deg: float = 15.0   # Minimum downward tool0 pitch to avoid horizontal wrist sweep
    max_coupled_pitch_deg: float = 85.0
    min_link6_z_m: float = 0.110          # Minimum wrist housing center Z above table (m)


def evaluate_4dof_target_reachability(
    p_base: np.ndarray,
    adapter_length_m: float = 0.0,
    min_coupled_pitch_deg: float = 15.0,
    max_coupled_pitch_deg: float = 85.0,
    min_link6_z_m: float = 0.110,
) -> Tuple[bool, Optional[float], List[str]]:
    """Verify exact 4-DOF (J1, J2, J3, J6) reachability, joint limits, and achievable coupled pitch.

    Uses the exact SURGISUTURE AI 4-DOF link lengths from SURGISUTURE_Assemblage_V2.step:
      J1_Z = 0.135 m, L2 = 0.150 m, J3_Y_OFF = -0.060 m, L3_TO_J6 = 0.122575 m, J6_TO_TCP = 0.122220 m.
    Returns `(accessible, best_coupled_pitch_deg, reject_reasons)`.
    """
    x, y, z = float(p_base[0]), float(p_base[1]), float(p_base[2])
    j1_z, l2, y_off = 0.135, 0.150, -0.060
    l3_j6, j6_tcp = 0.122575 + float(adapter_length_m), 0.122220
    l_eff = l3_j6 + j6_tcp

    r_xy = math.hypot(x, y)
    if r_xy < abs(y_off) + 1e-6:
        return False, None, ['target_inside_4dof_dead_cylinder']

    phi = math.atan2(y, x)
    asin_val = math.asin(max(-1.0, min(1.0, y_off / r_xy)))
    q1_cands = [
        math.atan2(math.sin(phi - asin_val), math.cos(phi - asin_val)),
        math.atan2(math.sin(phi - (math.pi - asin_val)), math.cos(phi - (math.pi - asin_val))),
    ]
    z_p = z - j1_z
    valid_pitches: List[float] = []
    clearance_failed = False

    for q1 in q1_cands:
        if q1 < -1.5708 or q1 > 1.5708:
            continue
        x_p = math.cos(q1) * x + math.sin(q1) * y
        d2 = x_p * x_p + z_p * z_p
        sin_q3 = (l2 * l2 + l_eff * l_eff - d2) / (2.0 * l2 * l_eff)
        if abs(sin_q3) > 1.0 + 1e-6:
            continue
        sin_q3 = max(-1.0, min(1.0, sin_q3))
        q3_base = math.asin(sin_q3)
        for q3 in (q3_base, math.pi - q3_base if q3_base >= 0.0 else -math.pi - q3_base):
            q3 = math.atan2(math.sin(q3), math.cos(q3))
            if q3 < -1.5708 or q3 > 2.0944:
                continue
            A = l2 - l_eff * math.sin(q3)
            B = l_eff * math.cos(q3)
            if d2 < 1e-9:
                continue
            q2 = math.atan2((A * x_p - B * z_p) / d2, (B * x_p + A * z_p) / d2)
            if q2 < -1.5708 or q2 > 1.5708:
                continue
            pitch_rad = q2 + q3
            link6_z = j1_z + l2 * math.cos(q2) - l3_j6 * math.sin(pitch_rad)
            if link6_z < min_link6_z_m:
                clearance_failed = True
                continue
            valid_pitches.append(math.degrees(pitch_rad))

    if not valid_pitches:
        if clearance_failed:
            return False, None, ['4dof_wrist_clearance_violation']
        return False, None, ['target_outside_4dof_workspace']

    best_pitch = max(valid_pitches)
    if best_pitch < min_coupled_pitch_deg or best_pitch > max_coupled_pitch_deg:
        return False, round(best_pitch, 2), ['4dof_coupled_pitch_infeasible']
    return True, round(best_pitch, 2), []


def load_camera_calibration_yaml(path: str) -> CameraCalibrationModel:
    """Load pinhole intrinsics & extrinsic T_support_camera from YAML."""
    if not path or not os.path.exists(path):
        return CameraCalibrationModel()
    with open(path, 'r', encoding='utf-8') as f:
        data = yaml.safe_load(f) or {}

    K_raw = data.get('camera_matrix')
    D_raw = data.get('distortion_coefficients', [0.0, 0.0, 0.0, 0.0, 0.0])
    T_raw = data.get('T_support_camera')

    K = np.asarray(K_raw, dtype=np.float64).reshape((3, 3)) if K_raw is not None else None
    D = np.asarray(D_raw, dtype=np.float64).reshape((-1,)) if D_raw is not None else np.zeros(5, dtype=np.float64)
    T = np.asarray(T_raw, dtype=np.float64).reshape((4, 4)) if T_raw is not None else None

    return CameraCalibrationModel(
        calibration_id=str(data.get('calibration_id', 'uncalibrated')),
        calibration_validated=bool(data.get('calibration_validated', False)),
        image_width=int(data.get('image_width', 640)),
        image_height=int(data.get('image_height', 480)),
        camera_matrix=K,
        dist_coeffs=D,
        T_support_camera=T,
    )


def quaternion_translation_to_matrix(
    tx: float,
    ty: float,
    tz: float,
    qx: float,
    qy: float,
    qz: float,
    qw: float,
) -> np.ndarray:
    """Convert ROS 2 geometry_msgs/Transform into a 4x4 homogeneous matrix."""
    norm = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    if norm < 1e-12:
        raise ValueError('Invalid zero-norm TF2 quaternion')
    x, y, z, w = qx / norm, qy / norm, qz / norm, qw / norm
    R = np.array(
        [
            [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w)],
            [2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w)],
            [2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y)],
        ],
        dtype=np.float64,
    )
    T = np.eye(4, dtype=np.float64)
    T[:3, :3] = R
    T[:3, 3] = [tx, ty, tz]
    return T


# Optional callback returning 4x4 T_base_support matrix from ROS 2 TF2 buffer
TFLookupFn = Callable[[str, str], Optional[np.ndarray]]


class RGBPlaneCoordinateTransformer:
    """Projects RGB image pixels onto the calibrated silicone support plane and base_link frame."""

    def __init__(
        self,
        calibration: CameraCalibrationModel,
        plane: Optional[SupportPlaneGeometry] = None,
        support_frame_id: str = 'support',
        robot_base_frame_id: str = 'base_link',
        require_tf_to_base_link: bool = True,
        tf_lookup_fn: Optional[TFLookupFn] = None,
    ) -> None:
        self._cal = calibration
        self._plane = plane or SupportPlaneGeometry()
        self._support_frame = support_frame_id
        self._base_frame = robot_base_frame_id
        self._require_tf = bool(require_tf_to_base_link)
        self._tf_lookup_fn = tf_lookup_fn

    @property
    def calibration(self) -> CameraCalibrationModel:
        return self._cal

    def update_intrinsics_from_camera_info(
        self,
        width: int,
        height: int,
        k_flat: Sequence[float],
        d_flat: Sequence[float],
    ) -> None:
        """Update pinhole intrinsics from live /camera/camera_info (does NOT auto-validate extrinsics!)."""
        if len(k_flat) == 9:
            K = np.asarray(k_flat, dtype=np.float64).reshape((3, 3))
            if np.all(np.isfinite(K)) and K[0, 0] > 1.0 and K[1, 1] > 1.0:
                self._cal.camera_matrix = K
                self._cal.image_width = int(width)
                self._cal.image_height = int(height)
        if len(d_flat) >= 4:
            D = np.asarray(d_flat, dtype=np.float64).reshape((-1,))
            if np.all(np.isfinite(D)):
                self._cal.dist_coeffs = D

    def project_pixel_to_support_plane(self, u: float, v: float) -> Tuple[Optional[np.ndarray], Optional[str]]:
        """Cast calibrated pinhole ray from (u, v) and intersect with silicone support plane."""
        if not self._cal.is_usable():
            return None, 'calibration_not_validated'

        if not (0.0 <= u < float(self._cal.image_width) and 0.0 <= v < float(self._cal.image_height)):
            return None, 'pixel_out_of_image_bounds'

        assert self._cal.camera_matrix is not None and self._cal.T_support_camera is not None
        dist = self._cal.dist_coeffs if self._cal.dist_coeffs is not None else np.zeros(5, dtype=np.float64)

        pts = np.array([[[float(u), float(v)]]], dtype=np.float64)
        undist = cv2.undistortPoints(pts, self._cal.camera_matrix, dist)
        xn, yn = float(undist[0, 0, 0]), float(undist[0, 0, 1])
        ray_cam = np.array([xn, yn, 1.0], dtype=np.float64)

        R = self._cal.T_support_camera[:3, :3]
        O_sup = self._cal.T_support_camera[:3, 3]
        d_sup = R @ ray_cam

        if abs(float(d_sup[2])) < 1e-6:
            return None, 'ray_parallel_to_support_plane'

        t = (self._plane.plane_z_m - float(O_sup[2])) / float(d_sup[2])
        if not math.isfinite(t) or t <= 0.0:
            return None, 'intersection_behind_camera'

        p_sup = O_sup + t * d_sup
        if not np.all(np.isfinite(p_sup)):
            return None, 'non_finite_plane_intersection'
        return p_sup, None

    def _check_base_reachability(self, p_base: np.ndarray) -> Tuple[bool, List[str]]:
        lo = self._plane.base_reachable_min_xyz_m
        hi = self._plane.base_reachable_max_xyz_m
        in_box = (
            lo[0] <= float(p_base[0]) <= hi[0]
            and lo[1] <= float(p_base[1]) <= hi[1]
            and lo[2] <= float(p_base[2]) <= hi[2]
        )
        if not in_box:
            return False, ['target_outside_4dof_workspace']
        if self._plane.use_4dof_kinematic_check:
            ok, _pitch_deg, k_reasons = evaluate_4dof_target_reachability(
                p_base,
                adapter_length_m=self._plane.j6_adapter_length_m,
                min_coupled_pitch_deg=self._plane.min_coupled_pitch_deg,
                max_coupled_pitch_deg=self._plane.max_coupled_pitch_deg,
                min_link6_z_m=self._plane.min_link6_z_m,
            )
            return ok, k_reasons
        return True, []

    def transform_pair(self, pair: PixelSuturePair) -> Tuple[Optional[TransformedSuturePair3D], List[str]]:
        """Transform a single pixel entry/exit pair into separate 3D support & base_link targets."""
        reasons: List[str] = []
        if not self._cal.is_usable():
            return None, ['calibration_not_validated']

        e_sup, err_e = self.project_pixel_to_support_plane(pair.entry_px.x, pair.entry_px.y)
        x_sup, err_x = self.project_pixel_to_support_plane(pair.exit_px.x, pair.exit_px.y)
        if err_e:
            reasons.append(f'entry_{err_e}')
        if err_x:
            reasons.append(f'exit_{err_x}')
        if e_sup is None or x_sup is None:
            return None, reasons

        # Separate entry & exit 3D geometry on the support plane
        px_dist = math.hypot(pair.exit_px.x - pair.entry_px.x, pair.exit_px.y - pair.entry_px.y)
        spacing_mm = float(np.linalg.norm(x_sup - e_sup)) * 1000.0
        if px_dist < 1.0 or spacing_mm < 1e-3:
            return None, ['degenerate_entry_exit_pair']

        px_to_mm = spacing_mm / px_dist
        spacing_err_mm = abs(spacing_mm - self._plane.target_pair_spacing_mm)

        # Signed margin from silicone pad edges (mm)
        def _margin_mm(pt: np.ndarray) -> float:
            mx = (self._plane.pad_half_x_m - abs(float(pt[0]))) * 1000.0
            my = (self._plane.pad_half_y_m - abs(float(pt[1]))) * 1000.0
            return min(mx, my)

        margin_mm = min(_margin_mm(e_sup), _margin_mm(x_sup))
        if margin_mm < 0.0:
            reasons.append('out_of_support_pad_bounds')
        elif margin_mm < self._plane.min_margin_to_edge_mm:
            reasons.append('insufficient_edge_margin')

        if spacing_mm < self._plane.min_pair_spacing_mm or spacing_mm > self._plane.max_pair_spacing_mm:
            reasons.append('invalid_pair_spacing_mm')

        # Transform BOTH entry and exit into robot base_link frame via TF2
        e_base_list: Optional[List[float]] = None
        x_base_list: Optional[List[float]] = None
        accessible = False

        T_base_sup: Optional[np.ndarray] = None
        if self._tf_lookup_fn is not None:
            T_base_sup = self._tf_lookup_fn(self._base_frame, self._support_frame)

        if T_base_sup is not None and T_base_sup.shape == (4, 4) and np.all(np.isfinite(T_base_sup)):
            e_b = (T_base_sup @ np.array([e_sup[0], e_sup[1], e_sup[2], 1.0]))[:3]
            x_b = (T_base_sup @ np.array([x_sup[0], x_sup[1], x_sup[2], 1.0]))[:3]
            e_base_list = [round(float(v), 5) for v in e_b]
            x_base_list = [round(float(v), 5) for v in x_b]
            ok_e, r_e = self._check_base_reachability(e_b)
            ok_x, r_x = self._check_base_reachability(x_b)
            accessible = ok_e and ok_x
            if not accessible:
                reasons.extend(r_e + r_x)
        else:
            if self._require_tf:
                reasons.append('tf_base_link_unavailable')

        if not pair.visible:
            reasons.append('pair_not_visible')
        if pair.in_sutured_zone:
            reasons.append('in_sutured_zone')

        mid_sup = 0.5 * (e_sup + x_sup)
        admissible = len(reasons) == 0 and pair.visible and accessible and not pair.in_sutured_zone

        transformed = TransformedSuturePair3D(
            stitch_id=pair.stitch_id,
            entry_px=pair.entry_px,
            exit_px=pair.exit_px,
            entry_support_m=[round(float(v), 5) for v in e_sup],
            exit_support_m=[round(float(v), 5) for v in x_sup],
            midpoint_support_m=[round(float(v), 5) for v in mid_sup],
            entry_base_m=e_base_list,
            exit_base_m=x_base_list,
            px_to_mm=round(px_to_mm, 5),
            spacing_mm=round(spacing_mm, 3),
            spacing_error_mm=round(spacing_err_mm, 3),
            margin_to_edge_mm=round(margin_mm, 3),
            visible=pair.visible,
            calibrated=True,
            accessible=accessible,
            in_sutured_zone=pair.in_sutured_zone,
            admissible=admissible,
            reject_reasons=list(dict.fromkeys(reasons)),
        )
        return transformed, list(dict.fromkeys(reasons))
