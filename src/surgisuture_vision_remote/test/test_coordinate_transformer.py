"""Unit tests for calibrated RGB pinhole ray-plane intersection and TF2 transformation."""

import numpy as np
import pytest

from surgisuture_vision_remote.coordinate_transformer import (
    CameraCalibrationModel,
    RGBPlaneCoordinateTransformer,
    SupportPlaneGeometry,
    quaternion_translation_to_matrix,
)
from surgisuture_vision_remote.inference_schemas import PixelCoord, PixelSuturePair


def _overhead_calibrated_model(validated: bool = True) -> CameraCalibrationModel:
    # Overhead camera mounted 0.50 m above support plane looking straight down (-Z_support):
    # X_cam -> +X_support, Y_cam -> -Y_support, Z_cam -> -Z_support
    K = np.array(
        [
            [500.0, 0.0, 320.0],
            [0.0, 500.0, 240.0],
            [0.0, 0.0, 1.0],
        ],
        dtype=np.float64,
    )
    T_sup_cam = np.array(
        [
            [1.0, 0.0, 0.0, 0.0],
            [0.0, -1.0, 0.0, 0.0],
            [0.0, 0.0, -1.0, 0.50],
            [0.0, 0.0, 0.0, 1.0],
        ],
        dtype=np.float64,
    )
    return CameraCalibrationModel(
        calibration_id='calib-test-v1',
        calibration_validated=validated,
        image_width=640,
        image_height=480,
        camera_matrix=K,
        dist_coeffs=np.zeros(5, dtype=np.float64),
        T_support_camera=T_sup_cam,
    )


def test_calibrated_overhead_ray_plane_projects_separate_entry_and_exit_3d() -> None:
    # Support frame located at [0.35, -0.03, 0.08] in base_link (matches workstation_zones.yaml!)
    T_base_sup = quaternion_translation_to_matrix(0.35, -0.03, 0.08, 0.0, 0.0, 0.0, 1.0)
    tr = RGBPlaneCoordinateTransformer(
        calibration=_overhead_calibrated_model(validated=True),
        plane=SupportPlaneGeometry(plane_z_m=0.0, target_pair_spacing_mm=10.0),
        require_tf_to_base_link=True,
        tf_lookup_fn=lambda target, src: T_base_sup if (target == 'base_link' and src == 'support') else None,
    )

    # At z=0.50m, fx=fy=500 -> 1 px == 1.0 mm on support plane!
    # Entry at (320, 245) -> y_sup = -0.005 m; Exit at (320, 235) -> y_sup = +0.005 m => spacing = 10.0 mm
    pair = PixelSuturePair(
        stitch_id=1,
        entry_px=PixelCoord(x=320.0, y=245.0),
        exit_px=PixelCoord(x=320.0, y=235.0),
    )
    res, reasons = tr.transform_pair(pair)
    assert reasons == []
    assert res is not None
    assert res.admissible is True
    assert res.calibrated is True
    assert res.accessible is True
    assert res.entry_support_m == pytest.approx([0.0, -0.005, 0.0], abs=1e-4)
    assert res.exit_support_m == pytest.approx([0.0, +0.005, 0.0], abs=1e-4)
    assert res.midpoint_support_m == pytest.approx([0.0, 0.0, 0.0], abs=1e-4)
    assert res.entry_base_m == pytest.approx([0.35, -0.035, 0.08], abs=1e-4)
    assert res.exit_base_m == pytest.approx([0.35, -0.025, 0.08], abs=1e-4)
    assert res.px_to_mm == pytest.approx(1.0, abs=1e-3)
    assert res.spacing_mm == pytest.approx(10.0, abs=1e-2)
    assert res.spacing_error_mm == pytest.approx(0.0, abs=1e-2)


def test_unvalidated_calibration_and_missing_tf_are_strictly_rejected() -> None:
    pair = PixelSuturePair(
        stitch_id=1,
        entry_px=PixelCoord(x=320.0, y=245.0),
        exit_px=PixelCoord(x=320.0, y=235.0),
    )
    # 1. Uncalibrated -> MUST return None with calibration_not_validated
    tr_uncal = RGBPlaneCoordinateTransformer(
        calibration=_overhead_calibrated_model(validated=False),
        require_tf_to_base_link=True,
    )
    res_uncal, reasons_uncal = tr_uncal.transform_pair(pair)
    assert res_uncal is None
    assert 'calibration_not_validated' in reasons_uncal

    # 2. Validated calibration but TF2 base_link unavailable -> MUST NOT be admissible!
    tr_notf = RGBPlaneCoordinateTransformer(
        calibration=_overhead_calibrated_model(validated=True),
        require_tf_to_base_link=True,
        tf_lookup_fn=lambda _t, _s: None,
    )
    res_notf, reasons_notf = tr_notf.transform_pair(pair)
    assert res_notf is not None
    assert res_notf.admissible is False
    assert res_notf.accessible is False
    assert 'tf_base_link_unavailable' in reasons_notf


def test_camera_pointing_away_from_plane_is_rejected() -> None:
    cal = _overhead_calibrated_model(validated=True)
    # Flip Z_cam so camera points upward away from z=0 support plane
    cal.T_support_camera[2, 2] = +1.0
    tr = RGBPlaneCoordinateTransformer(calibration=cal, require_tf_to_base_link=False)
    pt, err = tr.project_pixel_to_support_plane(320.0, 240.0)
    assert pt is None
    assert err == 'intersection_behind_camera'


def test_4dof_reachability_rejects_former_6dof_outer_zone_and_infeasible_pitch() -> None:
    # Former 6-DOF reachable point at X = 0.45 m exceeds 4-DOF max reach (~0.399 m) -> MUST reject!
    T_base_sup_far = quaternion_translation_to_matrix(0.45, -0.03, 0.08, 0.0, 0.0, 0.0, 1.0)
    tr_far = RGBPlaneCoordinateTransformer(
        calibration=_overhead_calibrated_model(validated=True),
        plane=SupportPlaneGeometry(plane_z_m=0.0, target_pair_spacing_mm=10.0),
        require_tf_to_base_link=True,
        tf_lookup_fn=lambda target, src: T_base_sup_far if (target == 'base_link' and src == 'support') else None,
    )
    pair = PixelSuturePair(
        stitch_id=1,
        entry_px=PixelCoord(x=320.0, y=245.0),
        exit_px=PixelCoord(x=320.0, y=235.0),
    )
    res_far, reasons_far = tr_far.transform_pair(pair)
    assert res_far is not None
    assert res_far.accessible is False
    assert res_far.admissible is False
    assert 'target_outside_4dof_workspace' in reasons_far

    # Legacy Zone C at X = 0.35 m achieves only ~25.6 deg coupled pitch: if task requires >= 42 deg, reject!
    T_base_sup_leg = quaternion_translation_to_matrix(0.35, -0.03, 0.08, 0.0, 0.0, 0.0, 1.0)
    tr_steep = RGBPlaneCoordinateTransformer(
        calibration=_overhead_calibrated_model(validated=True),
        plane=SupportPlaneGeometry(plane_z_m=0.0, target_pair_spacing_mm=10.0, min_coupled_pitch_deg=42.0),
        require_tf_to_base_link=True,
        tf_lookup_fn=lambda target, src: T_base_sup_leg if (target == 'base_link' and src == 'support') else None,
    )
    res_steep, reasons_steep = tr_steep.transform_pair(pair)
    assert res_steep is not None
    assert res_steep.accessible is False
    assert '4dof_coupled_pitch_infeasible' in reasons_steep

    # Proposed compact 4-DOF Zone C at X = 0.235 m achieves ~46 deg coupled pitch -> ADMISSIBLE!
    T_base_sup_4dof = quaternion_translation_to_matrix(0.235, -0.03, 0.08, 0.0, 0.0, 0.0, 1.0)
    tr_ok = RGBPlaneCoordinateTransformer(
        calibration=_overhead_calibrated_model(validated=True),
        plane=SupportPlaneGeometry(plane_z_m=0.0, target_pair_spacing_mm=10.0, min_coupled_pitch_deg=42.0),
        require_tf_to_base_link=True,
        tf_lookup_fn=lambda target, src: T_base_sup_4dof if (target == 'base_link' and src == 'support') else None,
    )
    res_ok, reasons_ok = tr_ok.transform_pair(pair)
    assert res_ok is not None
    assert reasons_ok == []
    assert res_ok.accessible is True
    assert res_ok.admissible is True

