"""Automated unit tests for SURGISUTURE AI 4-DOF kinematics, 6x4 Jacobian, and constrained IK."""

import math
import os
import sys

import numpy as np
import pytest

_SIM_PKG = os.path.join(
    os.path.dirname(os.path.dirname(os.path.realpath(__file__))),
    'surgisuture_simulation',
)
if _SIM_PKG not in sys.path:
    sys.path.insert(0, _SIM_PKG)

import kinematics as kin  # noqa: E402


def test_canonical_four_dof_constants():
    assert kin.ARM_DOF == 4
    assert kin.JOINT_NAMES == ['joint_1', 'joint_2', 'joint_3', 'joint_6']
    assert 'joint_4' not in kin.JOINT_NAMES
    assert 'joint_5' not in kin.JOINT_NAMES
    assert kin.JOINT_LOWER.shape == (4,)
    assert kin.JOINT_UPPER.shape == (4,)
    assert kin.HOME_POSE_RAD.shape == (4,)
    assert kin.CAD_POSE_RAD.shape == (4,)


def test_fk_rejects_six_dof_vector_and_matches_zero_pose():
    with pytest.raises(ValueError):
        kin.forward_kinematics(np.zeros(6))

    tf = kin.forward_kinematics(np.zeros(4))
    assert set(tf.keys()) == {'base_link', 'link_1', 'link_2', 'link_3', 'link_6', 'tool0'}
    assert 'link_4' not in tf
    assert 'link_5' not in tf
    # At q = [0, 0, 0, 0]:
    #   link_3 origin = (0, -0.060, 0.285)
    #   link_6 origin = (0.122575, -0.060, 0.285)
    #   tool0  origin = (0.244795, -0.060, 0.285)
    np.testing.assert_allclose(tf['link_3'][:3, 3], [0.0, -0.060, 0.285], atol=1e-9)
    np.testing.assert_allclose(tf['link_6'][:3, 3], [0.122575, -0.060, 0.285], atol=1e-9)
    np.testing.assert_allclose(tf['tool0'][:3, 3], [0.244795, -0.060, 0.285], atol=1e-9)

    # With provisional 25 mm adapter: tool0 shifts strictly by +0.025 m along +X
    tf_ad = kin.forward_kinematics(np.zeros(4), adapter_length_m=0.025)
    assert 'j6_adapter_link' in tf_ad
    np.testing.assert_allclose(tf_ad['tool0'][:3, 3], [0.269795, -0.060, 0.285], atol=1e-9)


def test_spatial_jacobian_is_6x4_and_matches_finite_differences():
    q = np.array([0.35, -0.30, 0.75, -0.45])
    J_ana = kin.compute_spatial_jacobian(q)
    assert J_ana.shape == (6, 4)

    # Cross-check translational block (3x4) against central finite differences
    J_num_pos = kin.numerical_position_jacobian(q, eps=1e-6)
    assert J_num_pos.shape == (3, 4)
    np.testing.assert_allclose(J_ana[:3, :], J_num_pos, atol=1e-6)

    # J6 is coaxial with tool0 +X, so column 3 of translational Jacobian is identically zero
    np.testing.assert_allclose(J_ana[:3, 3], [0.0, 0.0, 0.0], atol=1e-12)

    # Cross-check rotational block (3x4) against finite differences of rotation matrix:
    # skew(w_i) = (dR/dq_i) * R^T
    eps = 1e-6
    R0 = kin.forward_kinematics(q)['tool0'][:3, :3]
    for col in range(4):
        qp = q.copy()
        qm = q.copy()
        qp[col] += eps
        qm[col] -= eps
        Rp = kin.forward_kinematics(qp)['tool0'][:3, :3]
        Rm = kin.forward_kinematics(qm)['tool0'][:3, :3]
        skew_w = ((Rp - Rm) / (2.0 * eps)) @ R0.T
        w_num = np.array([skew_w[2, 1], skew_w[0, 2], skew_w[1, 0]])
        np.testing.assert_allclose(J_ana[3:, col], w_num, atol=1e-6)


def test_coupled_pitch_invariant_in_4dof():
    # For any q1 and q6, downward pitch of tool0 +X equals q2 + q3 (for q2+q3 in (-pi/2, pi/2))
    for q1 in (-0.6, 0.0, 0.8):
        for q6 in (-1.2, 0.0, 1.1):
            q = np.array([q1, -0.25, 0.85, q6])
            pitch = kin.tcp_pitch_rad(kin.forward_kinematics(q)['tool0'])
            assert abs(pitch - (q[1] + q[2])) < 1e-9


def test_analytical_and_constrained_ik_roundtrip_and_rejection():
    q_true = np.array([0.22, -0.35, 0.95, -0.70])
    p_true = kin.forward_kinematics(q_true)['tool0'][:3, 3]
    pitch_true = kin.tcp_pitch_rad(kin.forward_kinematics(q_true)['tool0'])

    q_sol, info = kin.solve_ik_4dof_task_constrained(
        p_true, desired_roll=-0.70, desired_pitch=pitch_true, max_pitch_err_rad=0.05
    )
    assert info['feasible'] is True
    assert q_sol is not None
    assert info['pos_err_mm'] < 0.05
    assert abs(q_sol[3] - (-0.70)) < 1e-6
    p_sol = kin.forward_kinematics(q_sol)['tool0'][:3, 3]
    np.testing.assert_allclose(p_sol, p_true, atol=1e-4)

    # Unreachable outer target (X = 0.60 m exceeds max reach ~0.399 m) MUST fail cleanly
    q_far, info_far = kin.solve_ik_4dof_task_constrained(np.array([0.60, 0.0, 0.15]))
    assert q_far is None
    assert info_far['feasible'] is False
    assert 'max reach' in str(info_far['reason']).lower()

    # Over-constrained pitch impossible for 4-DOF at p_true (asking for -0.5 rad when coupled pitch is +0.6 rad)
    q_bad_pitch, info_bad_pitch = kin.solve_ik_4dof_task_constrained(
        p_true, desired_roll=0.0, desired_pitch=-0.50, max_pitch_err_rad=0.05
    )
    assert q_bad_pitch is None
    assert info_bad_pitch['feasible'] is False
    assert 'coupled 4-dof pitch' in str(info_bad_pitch['reason']).lower()

    # Inner lateral dead cylinder (r_xy < 60 mm) MUST fail cleanly
    q_inner, info_inner = kin.solve_ik_4dof_task_constrained(np.array([0.02, 0.01, 0.15]))
    assert q_inner is None
    assert info_inner['feasible'] is False


def test_singularity_detection_at_full_extension():
    # At q3 = -pi/2, forearm aligns radially with upper arm (full extension singularity: sigma_min_pos == 0)
    q_sing = np.array([0.0, 0.30, -math.pi / 2.0, 0.0])
    ok, reason, smin = kin.check_pose_safety(q_sing, min_l6_center_z=0.0, min_tool0_z=0.0)
    assert ok is False
    assert smin < 1e-3
    assert 'singular' in reason.lower()
