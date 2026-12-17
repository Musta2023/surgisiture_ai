"""Exact 4-DOF forward/inverse kinematics, 6x4 spatial Jacobian, and workspace analysis
for the SURGISUTURE AI 4-DOF surgical arm (`J1 -> J2 -> J3 -> J6 -> Gripper`).

Architecture notes:
  - Permanently removed `joint_4` (forearm roll) and `joint_5` (wrist pitch).
  - Canonical arm ordering: `['joint_1', 'joint_2', 'joint_3', 'joint_6']`.
  - Gripper (`gripper_left_finger_joint`, `gripper_right_finger_joint`) is an independent
    actuator and is NOT counted as an arm positioning DOF.
  - Because `joint_5` is removed, TCP pitch relative to horizontal is geometrically coupled
    to shoulder + elbow angles: `theta_pitch = q2 + q3` (uniquely determined by target `(r, z)`
    up to elbow-up / elbow-down branch selection).
  - Therefore, the 4-DOF arm independently controls 4 task coordinates: `(X, Y, Z, roll_J6)`.
    Arbitrary 6-DOF Cartesian orientations are mathematically infeasible; constrained IK
    explicitly reports infeasibility instead of forcing invalid trajectories.
"""

from __future__ import annotations

import math
from typing import Dict, List, Optional, Tuple

import numpy as np
from scipy.optimize import least_squares

# Canonical 4-DOF arm ordering (NEVER rename joint_6 to joint_4!)
JOINT_NAMES: List[str] = ['joint_1', 'joint_2', 'joint_3', 'joint_6']
ARM_DOF: int = 4

# Exact link geometry (meters) derived from SURGISUTURE_Assemblage_V2.step
# Provisional coaxial mount (`j6_adapter_length_m = 0.0`): link_3 distal X-axis flange
# directly hosts joint_6 (identical CAD flange geometry to former link_5).
J1_Z: float = 0.135
L2_UPPER: float = 0.150
J3_Y_OFF: float = -0.060
L3_TO_J6: float = 0.122575
DEFAULT_J6_ADAPTER_LENGTH_M: float = 0.0
J6_TO_TCP: float = 0.122220
L_FOREARM_TCP_NOMINAL: float = L3_TO_J6 + J6_TO_TCP  # 0.244795 m (at adapter = 0)

# Needle geometry in needle local frame (origin = center of curvature, arc in Y-Z plane, R=16 mm)
GRASP_PITCH_ZONE_BD: float = 0.65
GRASP_ROLL_ZONE_B: float = -1.15
NEEDLE_GRASP_OFFSET_IN_NEEDLE = np.array([0.0, -0.004141, -0.015455], dtype=float)
NEEDLE_TIP_IN_NEEDLE = np.array([0.0, 0.015608, -0.003520], dtype=float)
NEEDLE_TIP_TANGENT_IN_NEEDLE = np.array(
    [0.0, math.cos(math.radians(75.0)), math.sin(math.radians(75.0))], dtype=float
)
NEEDLE_TIP_IN_TOOL0 = np.array([0.001332, -0.007467, 0.021794], dtype=float)
NEEDLE_TIP_TANGENT_IN_TOOL0 = np.array([-0.46679, -0.68723, 0.55662], dtype=float)
NEEDLE_BOTTOM_IN_TOOL0 = np.array([0.002103, 0.000653, 0.003550], dtype=float)

# Gazebo / URDF physical joint bounds for [joint_1, joint_2, joint_3, joint_6] (rad)
JOINT_LOWER = np.array([-1.570796, -1.570796, -1.570796, -1.570796], dtype=float)
JOINT_UPPER = np.array([1.570796, 1.570796, 2.094395, 1.570796], dtype=float)

# Software IK planning limits with >= 0.08–0.12 rad margin inside Gazebo DART hard stops
IK_LOWER = JOINT_LOWER + 0.08
IK_UPPER = JOINT_UPPER - 0.12

# Reference 4-DOF poses [joint_1, joint_2, joint_3, joint_6] (rad)
CAD_POSE_RAD = np.array([0.0, -0.400560, 0.850786, 0.0], dtype=float)
# Elevated, fixture-clear 4-DOF HOME: tool0 ~ [0.193, -0.060, 0.196] m, pitch = +0.35 rad (+20.1 deg)
HOME_POSE_RAD = np.array([0.0, -0.250, 0.600, 0.0], dtype=float)


def _validate_q4(q: np.ndarray) -> np.ndarray:
    arr = np.asarray(q, dtype=float).reshape((-1,))
    if arr.shape[0] != ARM_DOF:
        raise ValueError(
            f'Expected {ARM_DOF}-DOF joint vector for {JOINT_NAMES}, got shape {arr.shape}'
        )
    if not np.all(np.isfinite(arr)):
        raise ValueError(f'Non-finite joint values in q={arr}')
    return arr


def _t_xyz(x: float, y: float, z: float) -> np.ndarray:
    t = np.eye(4, dtype=float)
    t[:3, 3] = [x, y, z]
    return t


def _t_rot(axis: str, angle: float) -> np.ndarray:
    t = np.eye(4, dtype=float)
    c, s = math.cos(angle), math.sin(angle)
    if axis == 'x':
        t[:3, :3] = [[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]]
    elif axis == 'y':
        t[:3, :3] = [[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]]
    elif axis == 'z':
        t[:3, :3] = [[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]]
    else:
        raise ValueError(f'Unsupported rotation axis: {axis}')
    return t


def forward_kinematics(
    q: np.ndarray,
    adapter_length_m: float = DEFAULT_J6_ADAPTER_LENGTH_M,
) -> Dict[str, np.ndarray]:
    """Return 4x4 homogeneous transforms in base_link/world frame for every 4-DOF link and tool0.

    Kinematic chain:
      base_link -> (0, 0, J1_Z) Rz(q0) -> link_1
                -> Ry(q1)              -> link_2
                -> (0, J3_Y_OFF, L2) Ry(q2) -> link_3
                -> (L3_TO_J6 + adapter, 0, 0) Rx(q3) -> link_6
                -> (J6_TO_TCP, 0, 0)   -> tool0
    """
    q4 = _validate_q4(q)
    if adapter_length_m < 0.0 or not math.isfinite(adapter_length_m):
        raise ValueError(f'Invalid adapter_length_m={adapter_length_m}')

    tf: Dict[str, np.ndarray] = {}
    tf['base_link'] = np.eye(4, dtype=float)
    tf['link_1'] = tf['base_link'] @ _t_xyz(0.0, 0.0, J1_Z) @ _t_rot('z', q4[0])
    tf['link_2'] = tf['link_1'] @ _t_rot('y', q4[1])
    tf['link_3'] = tf['link_2'] @ _t_xyz(0.0, J3_Y_OFF, L2_UPPER) @ _t_rot('y', q4[2])
    if adapter_length_m > 0.0:
        tf['j6_adapter_link'] = tf['link_3'] @ _t_xyz(L3_TO_J6, 0.0, 0.0)
        tf['link_6'] = tf['j6_adapter_link'] @ _t_xyz(adapter_length_m, 0.0, 0.0) @ _t_rot('x', q4[3])
    else:
        tf['link_6'] = tf['link_3'] @ _t_xyz(L3_TO_J6, 0.0, 0.0) @ _t_rot('x', q4[3])
    tf['tool0'] = tf['link_6'] @ _t_xyz(J6_TO_TCP, 0.0, 0.0)
    return tf


def tcp_pitch_rad(T_tool0: np.ndarray) -> float:
    """Downward pitch of tool0 +X axis relative to horizontal plane (positive = pointing downward).

    For the 4-DOF arm, tool0 +X depends only on (q1, q2, q3); specifically, its elevation angle is
    uniquely `pitch = q2 + q3` (invariant to J6 roll because J6 rotates around tool0 +X!).
    """
    return float(math.atan2(-T_tool0[2, 0], math.hypot(T_tool0[0, 0], T_tool0[1, 0])))


def compute_spatial_jacobian(
    q: np.ndarray,
    adapter_length_m: float = DEFAULT_J6_ADAPTER_LENGTH_M,
) -> np.ndarray:
    """Exact analytic 6x4 spatial TCP Jacobian [J_v; J_w] in base_link frame.

    Columns correspond strictly to [joint_1, joint_2, joint_3, joint_6].
    For revolute joint i with origin o_i and unit axis z_i expressed in base_link:
      J_v[:, i] = z_i x (p_tcp - o_i)
      J_w[:, i] = z_i
    """
    tf = forward_kinematics(q, adapter_length_m=adapter_length_m)
    p_tcp = tf['tool0'][:3, 3]

    # Joint origins & unit rotation axes in world/base_link frame
    # J1: rotates around base_link/link_1 Z axis at link_1 origin
    # J2: rotates around link_1/link_2 Y axis at link_2 origin
    # J3: rotates around link_2/link_3 Y axis at link_3 origin
    # J6: rotates around link_3/link_6 X axis at link_6 origin
    joint_frames = [
        (tf['link_1'][:3, 3], tf['link_1'][:3, 2]),  # J1: Z axis
        (tf['link_2'][:3, 3], tf['link_2'][:3, 1]),  # J2: Y axis
        (tf['link_3'][:3, 3], tf['link_3'][:3, 1]),  # J3: Y axis
        (tf['link_6'][:3, 3], tf['link_6'][:3, 0]),  # J6: X axis (coaxial with tool0!)
    ]

    J = np.zeros((6, ARM_DOF), dtype=float)
    for col, (o_i, axis_i) in enumerate(joint_frames):
        J[:3, col] = np.cross(axis_i, p_tcp - o_i)
        J[3:, col] = axis_i
    return J


def numerical_position_jacobian(
    q: np.ndarray,
    eps: float = 1e-5,
    adapter_length_m: float = DEFAULT_J6_ADAPTER_LENGTH_M,
) -> np.ndarray:
    """3x4 central-difference translational Jacobian of tool0 (cross-check against analytic J[:3, :])."""
    q0 = _validate_q4(q)
    J = np.zeros((3, ARM_DOF), dtype=float)
    for i in range(ARM_DOF):
        qp = q0.copy()
        qm = q0.copy()
        qp[i] += eps
        qm[i] -= eps
        pp = forward_kinematics(qp, adapter_length_m=adapter_length_m)['tool0'][:3, 3]
        pm = forward_kinematics(qm, adapter_length_m=adapter_length_m)['tool0'][:3, 3]
        J[:, i] = (pp - pm) / (2.0 * eps)
    return J


def compute_manipulability(
    q: np.ndarray,
    adapter_length_m: float = DEFAULT_J6_ADAPTER_LENGTH_M,
) -> Dict[str, float]:
    """Compute translational (3x4) and spatial (6x4) singular-value manipulability metrics."""
    J_spatial = compute_spatial_jacobian(q, adapter_length_m=adapter_length_m)
    J_pos = J_spatial[:3, :]  # Note: col 3 (J6) is identically 0 for tool0 origin since J6 is coaxial!

    s_pos = np.linalg.svd(J_pos, compute_uv=False)
    s_spatial = np.linalg.svd(J_spatial, compute_uv=False)
    smin_pos = float(s_pos[-1])
    smax_pos = float(s_pos[0])
    smin_spatial = float(s_spatial[-1])
    smax_spatial = float(s_spatial[0])

    return {
        'sigma_min_pos': smin_pos,
        'sigma_max_pos': smax_pos,
        'cond_pos': float(smax_pos / smin_pos) if smin_pos > 1e-9 else float('inf'),
        'yoshikawa_pos': float(np.prod(s_pos)),
        'sigma_min_spatial': smin_spatial,
        'sigma_max_spatial': smax_spatial,
        'cond_spatial': float(smax_spatial / smin_spatial) if smin_spatial > 1e-9 else float('inf'),
    }


def analytical_4dof_ik_branches(
    target_xyz: np.ndarray,
    desired_roll: float = 0.0,
    adapter_length_m: float = DEFAULT_J6_ADAPTER_LENGTH_M,
    use_ik_margins: bool = False,
) -> List[Dict[str, object]]:
    """Exact closed-form 4-DOF IK solutions for tool0 position (X, Y, Z) and J6 roll.

    Because of the Y-offset `J3_Y_OFF = -0.060 m`, in the rotated J1 frame:
      x_p = cos(q1)*x + sin(q1)*y  = L2*sin(q2) + L_eff*cos(q2 + q3)
      y_p = -sin(q1)*x + cos(q1)*y = J3_Y_OFF  (-0.060 m)
      z_p = z - J1_Z               = L2*cos(q2) - L_eff*sin(q2 + q3)

    Solving for q1 gives up to 2 azimuth solutions (standard + flipped); solving the planar
    2-link triangle in (x_p, z_p) gives elbow-up and elbow-down solutions. Each valid branch
    fixes `theta_pitch = q2 + q3` rigidly!
    """
    x, y, z = [float(v) for v in np.asarray(target_xyz, dtype=float).reshape((3,))]
    L_eff = L3_TO_J6 + float(adapter_length_m) + J6_TO_TCP
    lo = IK_LOWER if use_ik_margins else JOINT_LOWER
    hi = IK_UPPER if use_ik_margins else JOINT_UPPER

    r_xy = math.hypot(x, y)
    if r_xy < abs(J3_Y_OFF) + 1e-6:
        return []  # Inside shoulder-offset dead cylinder (r < 60 mm)

    # -sin(q1)*x + cos(q1)*y = J3_Y_OFF  =>  sin(phi - q1) = J3_Y_OFF / r_xy where phi = atan2(y, x)
    phi = math.atan2(y, x)
    ratio_y = float(np.clip(J3_Y_OFF / r_xy, -1.0, 1.0))
    asin_val = math.asin(ratio_y)
    # Primary forward-facing branch: x_p = +sqrt(r_xy^2 - J3_Y_OFF^2) > 0
    q1_candidates = [
        math.atan2(math.sin(phi - asin_val), math.cos(phi - asin_val)),
        math.atan2(math.sin(phi - (math.pi - asin_val)), math.cos(phi - (math.pi - asin_val))),
    ]

    z_p = z - J1_Z
    solutions: List[Dict[str, object]] = []
    q6_clamped = float(desired_roll)

    for q1 in q1_candidates:
        if q1 < lo[0] - 1e-6 or q1 > hi[0] + 1e-6:
            continue
        x_p = math.cos(q1) * x + math.sin(q1) * y
        # Planar distance squared: x_p^2 + z_p^2 = L2^2 + L_eff^2 + 2*L2*L_eff*sin(q3)?
        # Let's check exact identity:
        #   x_p = L2*sin(q2) + L_eff*cos(q2+q3)
        #   z_p = L2*cos(q2) - L_eff*sin(q2+q3)
        # Squaring & summing:
        #   x_p^2 + z_p^2 = L2^2 + L_eff^2 + 2*L2*L_eff*(sin(q2)*cos(q2+q3) - cos(q2)*sin(q2+q3))
        #                 = L2^2 + L_eff^2 - 2*L2*L_eff*sin(q3)
        d2 = x_p * x_p + z_p * z_p
        sin_q3 = (L2_UPPER * L2_UPPER + L_eff * L_eff - d2) / (2.0 * L2_UPPER * L_eff)
        if abs(sin_q3) > 1.0 + 1e-7:
            continue
        sin_q3 = float(np.clip(sin_q3, -1.0, 1.0))
        q3_base = math.asin(sin_q3)
        # Two branches: q3 in [-pi/2, +pi/2] (elbow-up) and pi - q3_base (elbow-down/folded)
        branch_pairs = [
            ('elbow_up', q3_base),
            ('elbow_down', math.pi - q3_base if q3_base >= 0.0 else -math.pi - q3_base),
        ]
        for branch_name, q3 in branch_pairs:
            # Normalize q3 into [-pi, pi]
            q3 = math.atan2(math.sin(q3), math.cos(q3))
            if q3 < lo[2] - 1e-6 or q3 > hi[2] + 1e-6:
                continue
            # Solve for q2 from:
            #   x_p = A*sin(q2) + B*cos(q2)
            #   z_p = A*cos(q2) - B*sin(q2)
            # where A = L2 - L_eff*sin(q3), B = L_eff*cos(q3)
            A = L2_UPPER - L_eff * math.sin(q3)
            B = L_eff * math.cos(q3)
            # Matrix [[B, A], [A, -B]] * [cos(q2), sin(q2)]^T = [x_p, z_p]^T
            # Determinant = -(A^2 + B^2) = -d2
            if d2 < 1e-9:
                continue
            cos_q2 = (B * x_p + A * z_p) / d2
            sin_q2 = (A * x_p - B * z_p) / d2
            q2 = math.atan2(sin_q2, cos_q2)
            if q2 < lo[1] - 1e-6 or q2 > hi[1] + 1e-6:
                continue
            if q6_clamped < lo[3] - 1e-6 or q6_clamped > hi[3] + 1e-6:
                continue

            q_vec = np.array([
                float(np.clip(q1, lo[0], hi[0])),
                float(np.clip(q2, lo[1], hi[1])),
                float(np.clip(q3, lo[2], hi[2])),
                float(np.clip(q6_clamped, lo[3], hi[3])),
            ], dtype=float)
            tf = forward_kinematics(q_vec, adapter_length_m=adapter_length_m)
            err_m = float(np.linalg.norm(tf['tool0'][:3, 3] - np.array([x, y, z])))
            if err_m < 1e-4:
                manip = compute_manipulability(q_vec, adapter_length_m=adapter_length_m)
                solutions.append({
                    'q': q_vec,
                    'branch': branch_name,
                    'pos_err_m': err_m,
                    'pitch_rad': tcp_pitch_rad(tf['tool0']),
                    'link6_z_m': float(tf['link_6'][2, 3]),
                    'sigma_min_pos': manip['sigma_min_pos'],
                    'sigma_min_spatial': manip['sigma_min_spatial'],
                })

    return solutions


def check_pose_safety(
    q: np.ndarray,
    min_l6_center_z: float = 0.105,
    min_tool0_z: float = 0.065,
    min_sigma_pos: float = 0.010,
    adapter_length_m: float = DEFAULT_J6_ADAPTER_LENGTH_M,
) -> Tuple[bool, str, float]:
    """Reject joint-limit violations, near-singular configurations, or fixture collisions."""
    q4 = _validate_q4(q)
    if np.any(q4 < JOINT_LOWER - 1e-3) or np.any(q4 > JOINT_UPPER + 1e-3):
        return False, 'Joint limit violation', 0.0
    tf = forward_kinematics(q4, adapter_length_m=adapter_length_m)
    l6_z = float(tf['link_6'][2, 3])
    t0_z = float(tf['tool0'][2, 3])
    if l6_z < min_l6_center_z:
        return False, f'link_6 too low (z={l6_z*1000:.1f}mm < {min_l6_center_z*1000:.1f}mm)', 0.0
    if t0_z < min_tool0_z:
        return False, f'tool0 too low (z={t0_z*1000:.1f}mm < {min_tool0_z*1000:.1f}mm)', 0.0
    manip = compute_manipulability(q4, adapter_length_m=adapter_length_m)
    smin = manip['sigma_min_pos']
    if smin < min_sigma_pos:
        return False, f'Near-singular 4-DOF configuration (sigma_min_pos={smin:.4f})', smin
    return True, 'OK', smin


def solve_ik_4dof_task_constrained(
    target_xyz: np.ndarray,
    desired_roll: float = 0.0,
    desired_pitch: Optional[float] = None,
    max_pitch_err_rad: Optional[float] = None,
    q_seed: Optional[np.ndarray] = None,
    pos_tol_m: float = 0.002,
    min_l6_center_z: float = 0.095,
    min_tool0_z: float = 0.050,
    min_sigma_pos: float = 0.010,
    check_safety: bool = True,
    use_ik_margins: bool = False,
    adapter_length_m: float = DEFAULT_J6_ADAPTER_LENGTH_M,
) -> Tuple[Optional[np.ndarray], Dict[str, object]]:
    """Task-constrained 4-DOF IK prioritizing (X, Y, Z, roll_J6) with explicit feasibility reporting.

    Uses exact closed-form branch enumeration first (fast, globally optimal, never trapped in
    local minima), then verifies safety, singularity, and optional pitch constraint bounds.
    If unreachable or violating constraints, returns `(None, {'feasible': False, 'reason': ...})`
    rather than silently returning an invalid trajectory.
    """
    target = np.asarray(target_xyz, dtype=float).reshape((3,))
    if not np.all(np.isfinite(target)) or not math.isfinite(desired_roll):
        return None, {'feasible': False, 'reason': 'Non-finite target pose or roll'}

    lo = IK_LOWER if use_ik_margins else JOINT_LOWER
    hi = IK_UPPER if use_ik_margins else JOINT_UPPER
    if desired_roll < lo[3] - 1e-6 or desired_roll > hi[3] + 1e-6:
        return None, {
            'feasible': False,
            'reason': f'Requested J6 roll {desired_roll:.3f} rad outside limits [{lo[3]:.3f}, {hi[3]:.3f}]',
        }

    branches = analytical_4dof_ik_branches(
        target,
        desired_roll=desired_roll,
        adapter_length_m=adapter_length_m,
        use_ik_margins=use_ik_margins,
    )
    if not branches:
        # Compute geometric reach diagnostic to give an actionable failure reason
        L_eff = L3_TO_J6 + float(adapter_length_m) + J6_TO_TCP
        r_xy = math.hypot(target[0], target[1])
        if r_xy < abs(J3_Y_OFF):
            reason = f'Target inside J3 lateral dead cylinder (r_xy={r_xy*1000:.1f}mm < 60.0mm)'
        else:
            x_p = math.sqrt(max(0.0, r_xy * r_xy - J3_Y_OFF * J3_Y_OFF))
            d_sh = math.hypot(x_p, target[2] - J1_Z)
            max_r = L2_UPPER + L_eff
            min_r = abs(L_eff - L2_UPPER)
            if d_sh > max_r:
                reason = f'Target exceeds 4-DOF max reach ({d_sh*1000:.1f}mm > {max_r*1000:.1f}mm)'
            elif d_sh < min_r:
                reason = f'Target inside 4-DOF inner dead zone ({d_sh*1000:.1f}mm < {min_r*1000:.1f}mm)'
            else:
                reason = 'Target geometrically reachable only outside joint limits'
        return None, {'feasible': False, 'reason': reason}

    seed = HOME_POSE_RAD if q_seed is None else _validate_q4(q_seed)
    best_cand: Optional[Dict[str, object]] = None
    best_score = float('inf')
    reject_reasons: List[str] = []

    for b in branches:
        q_c = b['q']
        if check_safety:
            ok, msg, _ = check_pose_safety(
                q_c,
                min_l6_center_z=min_l6_center_z,
                min_tool0_z=min_tool0_z,
                min_sigma_pos=min_sigma_pos,
                adapter_length_m=adapter_length_m,
            )
            if not ok:
                reject_reasons.append(f"{b['branch']}: {msg}")
                continue
        if b['pos_err_m'] > pos_tol_m:
            reject_reasons.append(f"{b['branch']}: pos_err={b['pos_err_m']*1000:.2f}mm > tol")
            continue

        pitch_err = abs(float(b['pitch_rad']) - float(desired_pitch)) if desired_pitch is not None else 0.0
        if desired_pitch is not None and max_pitch_err_rad is not None and pitch_err > max_pitch_err_rad:
            reject_reasons.append(
                f"{b['branch']}: coupled 4-DOF pitch={math.degrees(float(b['pitch_rad'])):+.1f}deg "
                f"differs by {math.degrees(pitch_err):.1f}deg from desired "
                f"{math.degrees(float(desired_pitch)):+.1f}deg (max {math.degrees(max_pitch_err_rad):.1f}deg)"
            )
            continue

        # Prefer branch closer to seed, higher manipulability, and closer to desired pitch (if given)
        dist_seed = float(np.linalg.norm(q_c - seed))
        score = dist_seed + 1.5 * pitch_err - 0.5 * float(b['sigma_min_pos'])
        if score < best_score:
            best_score = score
            best_cand = b

    if best_cand is None:
        return None, {
            'feasible': False,
            'reason': '; '.join(reject_reasons) if reject_reasons else 'No feasible 4-DOF branch',
        }

    q_best = best_cand['q']
    pitch_rad = float(best_cand['pitch_rad'])
    return q_best, {
        'feasible': True,
        'reason': 'OK',
        'branch': str(best_cand['branch']),
        'pos_err_mm': round(float(best_cand['pos_err_m']) * 1000.0, 4),
        'actual_pitch_rad': round(pitch_rad, 5),
        'actual_pitch_deg': round(math.degrees(pitch_rad), 2),
        'pitch_err_deg': round(math.degrees(abs(pitch_rad - desired_pitch)), 2) if desired_pitch is not None else 0.0,
        'actual_roll_rad': round(float(q_best[3]), 5),
        'link6_z_m': round(float(best_cand['link6_z_m']), 5),
        'sigma_min_pos': round(float(best_cand['sigma_min_pos']), 5),
        'sigma_min_spatial': round(float(best_cand['sigma_min_spatial']), 5),
    }


def needle_bottom_world(
    q: np.ndarray,
    adapter_length_m: float = DEFAULT_J6_ADAPTER_LENGTH_M,
) -> np.ndarray:
    """Return world XYZ of the needle's lowest arc point when held at tool0."""
    t_tool = forward_kinematics(q, adapter_length_m=adapter_length_m)['tool0']
    return (t_tool @ np.array([*NEEDLE_BOTTOM_IN_TOOL0, 1.0]))[:3]


def needle_tip_world(
    q: np.ndarray,
    adapter_length_m: float = DEFAULT_J6_ADAPTER_LENGTH_M,
) -> Tuple[np.ndarray, np.ndarray]:
    """Return exact world (tip_xyz, tip_tangent) when needle is grasped at tool0."""
    t_tool = forward_kinematics(q, adapter_length_m=adapter_length_m)['tool0']
    p_tip = (t_tool @ np.array([*NEEDLE_TIP_IN_TOOL0, 1.0]))[:3]
    t_tip = t_tool[:3, :3] @ NEEDLE_TIP_TANGENT_IN_TOOL0
    return p_tip, t_tip


def solve_ik_tool0(
    target_tool0_xyz: np.ndarray,
    desired_pitch: float = 0.35,
    desired_roll: float = 0.0,
    q_seed: Optional[np.ndarray] = None,
    adapter_length_m: float = DEFAULT_J6_ADAPTER_LENGTH_M,
) -> Tuple[np.ndarray, float]:
    """Task-constrained 4-DOF IK placing tool0 directly at target_tool0_xyz with J6 = desired_roll.

    Note: In 4-DOF, pitch is coupled to (r, z); desired_pitch is used only to prefer between
    elbow-up and elbow-down branches when both are valid. Returns (q_sol, pos_err_m).
    """
    q_ana, info = solve_ik_4dof_task_constrained(
        target_tool0_xyz,
        desired_roll=desired_roll,
        desired_pitch=desired_pitch,
        max_pitch_err_rad=None,
        q_seed=q_seed,
        check_safety=False,
        adapter_length_m=adapter_length_m,
    )
    if q_ana is not None:
        return q_ana, float(info['pos_err_mm']) / 1000.0

    # Fallback bounded DLS to report actual closest achievable error (never claims zero error!)
    target = np.asarray(target_tool0_xyz, dtype=float)
    seed = HOME_POSE_RAD.copy() if q_seed is None else np.clip(_validate_q4(q_seed), JOINT_LOWER, JOINT_UPPER)
    if q_seed is None:
        seed[0] = float(np.clip(math.atan2(target[1] + 0.03, target[0]), JOINT_LOWER[0], JOINT_UPPER[0]))
        seed[3] = float(np.clip(desired_roll, JOINT_LOWER[3], JOINT_UPPER[3]))

    def residual(q: np.ndarray) -> np.ndarray:
        t_tool = forward_kinematics(q, adapter_length_m=adapter_length_m)['tool0']
        pos_err = (t_tool[:3, 3] - target) * 150.0
        roll_err = (q[3] - desired_roll) * 2.0
        reg = (q - seed) * 0.04
        return np.concatenate([pos_err, [roll_err], reg])

    res = least_squares(residual, seed, bounds=(JOINT_LOWER, JOINT_UPPER), max_nfev=250)
    q_sol = res.x
    pos_err_m = float(np.linalg.norm(
        forward_kinematics(q_sol, adapter_length_m=adapter_length_m)['tool0'][:3, 3] - target
    ))
    return q_sol, pos_err_m


def solve_ik_needle(
    target_xyz: np.ndarray,
    desired_pitch: float = 0.35,
    desired_roll: float = 0.0,
    q_seed: Optional[np.ndarray] = None,
    adapter_length_m: float = DEFAULT_J6_ADAPTER_LENGTH_M,
) -> Tuple[np.ndarray, float]:
    """Bounded 4-DOF DLS IK placing grasped needle bottom at target_xyz with J6 = desired_roll."""
    target = np.asarray(target_xyz, dtype=float)
    seed = HOME_POSE_RAD.copy() if q_seed is None else np.clip(_validate_q4(q_seed), JOINT_LOWER, JOINT_UPPER)
    if q_seed is None:
        seed[0] = float(np.clip(math.atan2(target[1] + 0.03, target[0]), JOINT_LOWER[0], JOINT_UPPER[0]))
        seed[3] = float(np.clip(desired_roll, JOINT_LOWER[3], JOINT_UPPER[3]))

    def residual(q: np.ndarray) -> np.ndarray:
        t_tool = forward_kinematics(q, adapter_length_m=adapter_length_m)['tool0']
        p_needle = (t_tool @ np.array([*NEEDLE_BOTTOM_IN_TOOL0, 1.0]))[:3]
        pos_err = (p_needle - target) * 150.0
        pitch_err = (tcp_pitch_rad(t_tool) - desired_pitch) * 0.25
        roll_err = (q[3] - desired_roll) * 2.5
        reg = (q - seed) * 0.04
        return np.concatenate([pos_err, [pitch_err, roll_err], reg])

    res = least_squares(residual, seed, bounds=(JOINT_LOWER, JOINT_UPPER), max_nfev=250)
    q_sol = res.x
    pos_err_m = float(np.linalg.norm(needle_bottom_world(q_sol, adapter_length_m=adapter_length_m) - target))
    return q_sol, pos_err_m


def solve_ik_needle_tip(
    target_tip_xyz: np.ndarray,
    desired_j6: float = -1.15,
    desired_pitch: float = 0.85,
    q_seed: Optional[np.ndarray] = None,
    desired_j4: float = 0.0,  # Ignored in 4-DOF; kept only for legacy signature compatibility
    tip_in_tool0: Optional[np.ndarray] = None,
    adapter_length_m: float = DEFAULT_J6_ADAPTER_LENGTH_M,
) -> Tuple[np.ndarray, float]:
    """Bounded 4-DOF IK placing the sharp needle tip at target_tip_xyz with desired J6 roll."""
    _ = desired_j4
    target = np.asarray(target_tip_xyz, dtype=float)
    tip_local_tool = NEEDLE_TIP_IN_TOOL0 if tip_in_tool0 is None else np.asarray(tip_in_tool0, dtype=float)
    j1_nom = float(np.clip(math.atan2(target[1] + 0.03, target[0]), IK_LOWER[0], IK_UPPER[0]))
    if q_seed is None:
        seed = np.array([j1_nom, -0.15, 0.90, desired_j6], dtype=float)
    else:
        seed = _validate_q4(q_seed)
    seed = np.clip(seed, IK_LOWER, IK_UPPER)

    def residual(q: np.ndarray) -> np.ndarray:
        tf = forward_kinematics(q, adapter_length_m=adapter_length_m)
        t_tool = tf['tool0']
        t_l6 = tf['link_6']
        p_tip = (t_tool @ np.array([*tip_local_tool, 1.0]))[:3]
        actual_pitch = tcp_pitch_rad(t_tool)
        l6_z_pen = max(0.0, 0.130 - t_l6[2, 3]) * 50.0
        return np.concatenate([
            (p_tip - target) * 200.0,
            [
                (actual_pitch - desired_pitch) * 1.5,
                (q[3] - desired_j6) * 4.0,
                l6_z_pen,
            ],
            (q - seed) * 0.15,
        ])

    res = least_squares(residual, seed, bounds=(IK_LOWER, IK_UPPER), max_nfev=300)
    q_sol = res.x
    p_tip = (forward_kinematics(q_sol, adapter_length_m=adapter_length_m)['tool0'] @ np.array([*tip_local_tool, 1.0]))[:3]
    return q_sol, float(np.linalg.norm(p_tip - target))


def interpolate_trajectory(
    q_waypoints: List[np.ndarray], steps_per_segment: int = 12
) -> List[np.ndarray]:
    """Minimum-jerk (quintic) smooth interpolation between 4-DOF joint waypoints."""
    if not q_waypoints:
        return []
    traj = [_validate_q4(q_waypoints[0]).copy()]
    for i in range(len(q_waypoints) - 1):
        q0, q1 = _validate_q4(q_waypoints[i]), _validate_q4(q_waypoints[i + 1])
        for k in range(1, steps_per_segment + 1):
            s = k / float(steps_per_segment)
            tau = 10.0 * s**3 - 15.0 * s**4 + 6.0 * s**5
            traj.append(q0 + tau * (q1 - q0))
    return traj


def pose_to_matrix(xyz: np.ndarray, quat_xyzw: np.ndarray) -> np.ndarray:
    """Build 4x4 SE(3) homogeneous transform from position [x,y,z] and quaternion [x,y,z,w]."""
    qx, qy, qz, qw = [float(v) for v in quat_xyzw]
    n = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    if n < 1e-9:
        qx, qy, qz, qw = 0.0, 0.0, 0.0, 1.0
    else:
        qx, qy, qz, qw = qx / n, qy / n, qz / n, qw / n
    T = np.eye(4, dtype=float)
    T[:3, :3] = [
        [1 - 2 * (qy * qy + qz * qz), 2 * (qx * qy - qz * qw),     2 * (qx * qz + qy * qw)],
        [2 * (qx * qy + qz * qw),     1 - 2 * (qx * qx + qz * qz), 2 * (qy * qz - qx * qw)],
        [2 * (qx * qz - qy * qw),     2 * (qy * qz + qx * qw),     1 - 2 * (qx * qx + qy * qy)],
    ]
    T[:3, 3] = np.asarray(xyz, dtype=float)
    return T


def compute_tool0_to_needle(
    q_actual: np.ndarray,
    needle_origin: np.ndarray,
    needle_quat_xyzw: np.ndarray,
    adapter_length_m: float = DEFAULT_J6_ADAPTER_LENGTH_M,
) -> np.ndarray:
    """Compute exact live 4x4 T_tool0_to_needle from current 4-DOF joints and needle world pose."""
    T_w_tool = forward_kinematics(q_actual, adapter_length_m=adapter_length_m)['tool0']
    T_w_ndl = pose_to_matrix(needle_origin, needle_quat_xyzw)
    return np.linalg.inv(T_w_tool) @ T_w_ndl


def transform_difference(T_a: np.ndarray, T_b: np.ndarray) -> Tuple[float, float]:
    """Return (translation_diff_m, rotation_diff_deg) between two 4x4 transforms."""
    dt = float(np.linalg.norm(T_a[:3, 3] - T_b[:3, 3]))
    R_rel = T_a[:3, :3].T @ T_b[:3, :3]
    cos_a = float(np.clip((np.trace(R_rel) - 1.0) * 0.5, -1.0, 1.0))
    deg = math.degrees(math.acos(cos_a))
    return dt, deg


def solve_ik_dynamic_regrasp(
    grasp_xyz: np.ndarray,
    local_tangent: np.ndarray,
    q_seed: Optional[np.ndarray] = None,
    desired_pitch: float = 0.85,
    desired_j6: float = 0.85,
    min_surface_z: float = 0.080,
    adapter_length_m: float = DEFAULT_J6_ADAPTER_LENGTH_M,
) -> Tuple[Optional[np.ndarray], Dict[str, object]]:
    """Solve collision-free, tangent-aligned 4-DOF dynamic regrasp pose on emerged needle segment.

    In 4-DOF, tool0 +X (approach axis) is fixed by (grasp_xyz) via coupled pitch `q2+q3`;
    J6 rotates the parallel gripper jaws around tool0 +X so tool0 Y becomes orthogonal to
    `local_tangent`. Explicitly rejects poses that violate clearance, position tolerance, or
    jaw-tangent alignment.
    """
    target = np.asarray(grasp_xyz, dtype=float)
    tan = np.asarray(local_tangent, dtype=float)
    tan_norm = float(np.linalg.norm(tan))
    tan = tan / tan_norm if tan_norm > 1e-6 else np.array([0.0, 0.6, 0.8])

    branches = analytical_4dof_ik_branches(
        target, desired_roll=0.0, adapter_length_m=adapter_length_m, use_ik_margins=True
    )
    if not branches:
        return None, {'feasible': False, 'reason': 'Regrasp target unreachable in 4-DOF workspace'}

    best_q: Optional[np.ndarray] = None
    best_score = float('inf')
    best_meta: Dict[str, object] = {}
    fail_reasons: List[str] = []

    for b in branches:
        q_base = b['q'].copy()
        # With q1, q2, q3 fixed, tool0_y(q6) = cos(q6)*y0 + sin(q6)*z0; minimize |dot(tool0_y(q6), tan)|
        tf0 = forward_kinematics(np.array([q_base[0], q_base[1], q_base[2], 0.0]), adapter_length_m=adapter_length_m)
        y0 = tf0['tool0'][:3, 1]
        z0 = tf0['tool0'][:3, 2]
        a = float(np.dot(y0, tan))
        c = float(np.dot(z0, tan))
        # Exact analytical J6 roll solving a*cos(q6) + c*sin(q6) = 0 -> tan(q6) = -a/c
        q6_opt_1 = math.atan2(-a, c)
        q6_opt_2 = math.atan2(a, -c)

        for q6_cand in (q6_opt_1, q6_opt_2):
            if q6_cand < IK_LOWER[3] or q6_cand > IK_UPPER[3]:
                continue
            q_cand = np.array([q_base[0], q_base[1], q_base[2], q6_cand], dtype=float)
            ok, msg, smin = check_pose_safety(
                q_cand,
                min_l6_center_z=0.118,
                min_tool0_z=max(0.078, min_surface_z + 0.001),
                adapter_length_m=adapter_length_m,
            )
            tf = forward_kinematics(q_cand, adapter_length_m=adapter_length_m)
            tt = tf['tool0']
            pos_err = float(np.linalg.norm(tt[:3, 3] - target))
            align_dot = abs(float(np.dot(tt[:3, 1], tan)))
            if ok and pos_err < 0.0035 and align_dot < 0.35:
                pitch_err = abs(tcp_pitch_rad(tt) - desired_pitch)
                seed_pen = float(np.linalg.norm(q_cand - _validate_q4(q_seed))) if q_seed is not None else 0.0
                score = pos_err * 100.0 + align_dot * 2.0 + pitch_err * 0.5 + 0.1 * seed_pen
                if score < best_score:
                    best_score = score
                    best_q = q_cand
                    best_meta = {
                        'feasible': True,
                        'branch': b['branch'],
                        'pos_err_mm': round(pos_err * 1000.0, 3),
                        'tangent_orthogonality_dot': round(align_dot, 4),
                        'actual_pitch_deg': round(math.degrees(tcp_pitch_rad(tt)), 2),
                        'sigma_min': round(smin, 4),
                        'tool0_xyz_m': [round(float(v), 5) for v in tt[:3, 3]],
                        'link6_z_m': round(float(tf['link_6'][2, 3]), 5),
                    }
            else:
                fail_reasons.append(msg if not ok else f'pos_err={pos_err*1000:.2f}mm align={align_dot:.2f}')

    if best_q is None:
        return None, {
            'feasible': False,
            'reason': '; '.join(fail_reasons) if fail_reasons else 'No feasible 4-DOF regrasp branch',
        }
    return best_q, best_meta


def plan_curved_extraction_trajectory(
    T_needle_curr: np.ndarray,
    T_tool0_to_needle_new: np.ndarray,
    q_seed: np.ndarray,
    z_surf_deformed: float = 0.080,
    max_rot_err_deg: float = 25.0,
    max_pos_err_mm: float = 5.0,
    adapter_length_m: float = DEFAULT_J6_ADAPTER_LENGTH_M,
) -> Tuple[List[np.ndarray], Dict[str, object]]:
    """Plan 4-DOF curved needle extraction waypoints with HONEST orientation feasibility checks.

    Because 4-DOF cannot independently control all 3 orientation angles along an arbitrary spatial
    curve, each step computes the actual position AND orientation tracking error and rejects
    the trajectory if position error exceeds `max_pos_err_mm` or orientation error exceeds
    `max_rot_err_deg`.
    """
    c_curv = T_needle_curr[:3, 3].copy()
    n_axis = T_needle_curr[:3, 0].copy()
    n_norm = float(np.linalg.norm(n_axis))
    n_axis = n_axis / n_norm if n_norm > 1e-6 else np.array([1.0, 0.0, 0.0])

    K = np.array([
        [0.0, -n_axis[2], n_axis[1]],
        [n_axis[2], 0.0, -n_axis[0]],
        [-n_axis[1], n_axis[0], 0.0],
    ], dtype=float)

    def rodrigues(ang: float) -> np.ndarray:
        return np.eye(3) + math.sin(ang) * K + (1.0 - math.cos(ang)) * (K @ K)

    p_tip_curr = (T_needle_curr @ np.array([*NEEDLE_TIP_IN_NEEDLE, 1.0]))[:3]
    p_tip_plus = c_curv + rodrigues(+0.20) @ (p_tip_curr - c_curv)
    p_tip_minus = c_curv + rodrigues(-0.20) @ (p_tip_curr - c_curv)
    rot_sign = +1.0 if p_tip_plus[2] >= p_tip_minus[2] else -1.0

    T_n2t_new = np.linalg.inv(T_tool0_to_needle_new)
    schedule = [
        (20.0, 0.004),
        (45.0, 0.010),
        (72.0, 0.018),
        (95.0, 0.028),
        (110.0, 0.040),
    ]
    waypoints: List[np.ndarray] = []
    seed = _validate_q4(q_seed).copy()
    peak_pos_err_mm = 0.0
    peak_rot_err_deg = 0.0
    min_l6_z_mm = 999.0

    for dth_deg, lift_z in schedule:
        R_step = rodrigues(rot_sign * math.radians(dth_deg))
        T_ndl_des = np.eye(4, dtype=float)
        T_ndl_des[:3, :3] = R_step @ T_needle_curr[:3, :3]
        T_ndl_des[:3, 3] = c_curv + np.array([0.0, 0.003 * (dth_deg / 110.0), lift_z])
        T_tool_des = T_ndl_des @ T_n2t_new
        p_td = T_tool_des[:3, 3]
        R_td = T_tool_des[:3, :3]

        def rf_pull(q: np.ndarray) -> np.ndarray:
            tf = forward_kinematics(q, adapter_length_m=adapter_length_m)
            tt = tf['tool0']
            t6 = tf['link_6']
            dp = (tt[:3, 3] - p_td) * 200.0
            dR = (tt[:3, :3] - R_td).ravel() * 8.0
            l6_pen = max(0.0, 0.130 - t6[2, 3]) * 50.0
            return np.concatenate([dp, dR, [l6_pen], (q - seed) * 0.18])

        q_sol = least_squares(
            rf_pull, np.clip(seed, IK_LOWER, IK_UPPER), bounds=(IK_LOWER, IK_UPPER), max_nfev=300
        ).x
        ok, msg, _ = check_pose_safety(
            q_sol, min_l6_center_z=0.115, min_tool0_z=z_surf_deformed - 0.001, adapter_length_m=adapter_length_m
        )
        if not ok:
            return [], {'feasible': False, 'reason': f'Extraction step +{dth_deg:.0f}deg: {msg}'}

        tf_sol = forward_kinematics(q_sol, adapter_length_m=adapter_length_m)
        pos_err_m, rot_err_deg = transform_difference(tf_sol['tool0'], T_tool_des)
        pos_err_mm = pos_err_m * 1000.0
        peak_pos_err_mm = max(peak_pos_err_mm, pos_err_mm)
        peak_rot_err_deg = max(peak_rot_err_deg, rot_err_deg)
        min_l6_z_mm = min(min_l6_z_mm, float(tf_sol['link_6'][2, 3]) * 1000.0)

        if pos_err_mm > max_pos_err_mm:
            return [], {
                'feasible': False,
                'reason': f'Extraction step +{dth_deg:.0f}deg: pos_err={pos_err_mm:.2f}mm > {max_pos_err_mm:.1f}mm',
            }
        if rot_err_deg > max_rot_err_deg:
            return [], {
                'feasible': False,
                'reason': (
                    f'Extraction step +{dth_deg:.0f}deg: 4-DOF orientation shortfall '
                    f'rot_err={rot_err_deg:.1f}deg > {max_rot_err_deg:.1f}deg (J4/J5 absent)'
                ),
            }

        waypoints.append(q_sol)
        seed = q_sol.copy()

    return waypoints, {
        'feasible': True,
        'num_waypoints': len(waypoints),
        'max_pos_err_mm': round(peak_pos_err_mm, 3),
        'max_rot_err_deg': round(peak_rot_err_deg, 2),
        'min_link6_z_mm': round(min_l6_z_mm, 2),
        'rot_sign': rot_sign,
    }


def solve_ik_seat_needle_pose(
    target_needle_center: np.ndarray,
    T_tool0_to_needle: np.ndarray,
    q_seed: Optional[np.ndarray] = None,
    desired_needle_rot: Optional[np.ndarray] = None,
    adapter_length_m: float = DEFAULT_J6_ADAPTER_LENGTH_M,
) -> Tuple[np.ndarray, float]:
    """Place the held needle center at a Zone B/D station using 4-DOF position-priority IK."""
    T_ndl_des = np.eye(4, dtype=float)
    T_ndl_des[:3, 3] = np.asarray(target_needle_center, dtype=float)
    if desired_needle_rot is not None:
        T_ndl_des[:3, :3] = desired_needle_rot
    T_tool_des = T_ndl_des @ np.linalg.inv(T_tool0_to_needle)
    p_td = T_tool_des[:3, 3]
    R_td = T_tool_des[:3, :3]
    j1 = float(np.clip(math.atan2(p_td[1] + 0.03, p_td[0]), JOINT_LOWER[0], JOINT_UPPER[0]))
    seed = (
        np.array([j1, -0.15, 0.80, 0.0], dtype=float)
        if q_seed is None
        else np.clip(_validate_q4(q_seed), JOINT_LOWER, JOINT_UPPER)
    )

    def rf(q: np.ndarray) -> np.ndarray:
        tf = forward_kinematics(q, adapter_length_m=adapter_length_m)
        tt = tf['tool0']
        t6 = tf['link_6']
        dp = (tt[:3, 3] - p_td) * 200.0
        dR = (tt[:3, :3] - R_td).ravel() * 6.0
        l6_pen = max(0.0, 0.125 - t6[2, 3]) * 50.0
        return np.concatenate([dp, dR, [l6_pen], (q - seed) * 0.08])

    q_sol = least_squares(
        rf, np.clip(seed, IK_LOWER, IK_UPPER), bounds=(IK_LOWER, IK_UPPER), max_nfev=300
    ).x
    T_ndl_act = forward_kinematics(q_sol, adapter_length_m=adapter_length_m)['tool0'] @ T_tool0_to_needle
    err = float(np.linalg.norm(T_ndl_act[:3, 3] - T_ndl_des[:3, 3]))
    return q_sol, err


def solve_ik_linear_retract(
    q_curr: np.ndarray,
    retract_along_x_m: float = 0.032,
    lift_z_m: float = 0.008,
    adapter_length_m: float = DEFAULT_J6_ADAPTER_LENGTH_M,
) -> Tuple[np.ndarray, float]:
    """Retract tool0 backward along its current finger axis (-tool0_x) holding J6 roll constant."""
    q0 = np.clip(_validate_q4(q_curr), IK_LOWER, IK_UPPER)
    T0 = forward_kinematics(q0, adapter_length_m=adapter_length_m)['tool0']
    p_target = T0[:3, 3] - retract_along_x_m * T0[:3, 0] + np.array([0.0, 0.0, lift_z_m])

    q_ana, info = solve_ik_4dof_task_constrained(
        p_target,
        desired_roll=float(q0[3]),
        q_seed=q0,
        check_safety=False,
        use_ik_margins=True,
        adapter_length_m=adapter_length_m,
    )
    if q_ana is not None:
        return q_ana, float(info['pos_err_mm']) / 1000.0

    def rf(q: np.ndarray) -> np.ndarray:
        T = forward_kinematics(q, adapter_length_m=adapter_length_m)['tool0']
        return np.concatenate([
            (T[:3, 3] - p_target) * 200.0,
            [(q[3] - q0[3]) * 25.0],
            (q - q0) * 0.25,
        ])

    q_sol = least_squares(rf, q0, bounds=(IK_LOWER, IK_UPPER), max_nfev=250).x
    err = float(np.linalg.norm(
        forward_kinematics(q_sol, adapter_length_m=adapter_length_m)['tool0'][:3, 3] - p_target
    ))
    return q_sol, err
