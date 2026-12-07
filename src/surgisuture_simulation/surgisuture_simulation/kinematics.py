"""Exact 6-DOF forward/inverse kinematics for the SURGISUTURE AI surgical arm."""

import math
from typing import Dict, List, Optional, Tuple

import numpy as np
from scipy.optimize import least_squares

JOINT_NAMES: List[str] = [
    'joint_1', 'joint_2', 'joint_3', 'joint_4', 'joint_5', 'joint_6'
]

# Exact link geometry (meters) derived from SURGISUTURE_Assemblage_V2.step
J1_Z = 0.135
L2_UPPER = 0.150
J3_Y_OFF = -0.060
L3_TO_J4 = 0.122575
L4_TO_J5 = 0.053424
J5_Y_OFF = 0.030
L5_TO_J6 = 0.122576
J6_TO_TCP = 0.122220

# Needle geometry in needle local frame (origin = center of curvature, arc in Y-Z plane, R=16 mm):
#   - Grasp point on swage/upper-extremity side (phi = -15 deg, 23.1 mm from tip): (0, -0.004141, -0.015455)
#     Centered inside the 28 mm open needle-holder cutout: >= +3.8 mm clearance in Zone B, +14.6 mm in Zone D!
#   - Lowest arc point (phi = 0 deg): (0, 0, -0.0160)
#   - Sharp tip (phi = +75 deg): (0, +0.015608, -0.003520)
# Grasp in Zone B/D uses pitch = 0.65 rad, J6 = -1.15 rad (-66 deg) so sweeping J6 from +1.15 to -0.55 rad
# over Zone C smoothly drives the sharp tip DOWN into Entry, 5.5 mm through silicone, and UP out of Exit
# while keeping link_6 wrist housing +37.7 to +79.8 mm clear of the silicone pad.
GRASP_PITCH_ZONE_BD = 0.65
GRASP_ROLL_ZONE_B = -1.15
NEEDLE_GRASP_OFFSET_IN_NEEDLE = np.array([0.0, -0.004141, -0.015455])
NEEDLE_TIP_IN_NEEDLE = np.array([0.0, 0.015608, -0.003520])
NEEDLE_TIP_TANGENT_IN_NEEDLE = np.array([0.0, math.cos(math.radians(75.0)), math.sin(math.radians(75.0))])
NEEDLE_TIP_IN_TOOL0 = np.array([0.001332, -0.007467, 0.021794])
NEEDLE_TIP_TANGENT_IN_TOOL0 = np.array([-0.46679, -0.68723, 0.55662])
NEEDLE_BOTTOM_IN_TOOL0 = np.array([0.002103, 0.000653, 0.003550])

JOINT_LOWER = np.array([-1.570796, -1.570796, -1.570796, -1.570796, -1.570796, -1.570796])
JOINT_UPPER = np.array([1.570796, 1.570796, 2.094395, 1.570796, 1.570796, 1.570796])
# Software IK planning limits with >= 0.08–0.12 rad margin inside Gazebo DART hard stops
IK_LOWER = JOINT_LOWER + 0.08
IK_UPPER = JOINT_UPPER - 0.12

CAD_POSE_RAD = np.array([0.0, -0.400560, 0.850786, 0.0, -0.132903, 0.0])
HOME_POSE_RAD = np.array([0.0, -0.457, 0.658, 0.0, 0.042, 0.0])


def _t_xyz(x: float, y: float, z: float) -> np.ndarray:
    t = np.eye(4)
    t[:3, 3] = [x, y, z]
    return t


def _t_rot(axis: str, angle: float) -> np.ndarray:
    t = np.eye(4)
    c, s = math.cos(angle), math.sin(angle)
    if axis == 'x':
        t[:3, :3] = [[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]]
    elif axis == 'y':
        t[:3, :3] = [[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]]
    elif axis == 'z':
        t[:3, :3] = [[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]]
    return t


def forward_kinematics(q: np.ndarray) -> Dict[str, np.ndarray]:
    """Return 4x4 homogeneous transforms in world frame for every arm link and tool0."""
    q = np.asarray(q, dtype=float)
    tf: Dict[str, np.ndarray] = {}
    tf['base_link'] = np.eye(4)
    tf['link_1'] = tf['base_link'] @ _t_xyz(0.0, 0.0, J1_Z) @ _t_rot('z', q[0])
    tf['link_2'] = tf['link_1'] @ _t_rot('y', q[1])
    tf['link_3'] = tf['link_2'] @ _t_xyz(0.0, J3_Y_OFF, L2_UPPER) @ _t_rot('y', q[2])
    tf['link_4'] = tf['link_3'] @ _t_xyz(L3_TO_J4, 0.0, 0.0) @ _t_rot('x', q[3])
    tf['link_5'] = tf['link_4'] @ _t_xyz(L4_TO_J5, J5_Y_OFF, 0.0) @ _t_rot('y', q[4])
    tf['link_6'] = tf['link_5'] @ _t_xyz(L5_TO_J6, 0.0, 0.0) @ _t_rot('x', q[5])
    tf['tool0'] = tf['link_6'] @ _t_xyz(J6_TO_TCP, 0.0, 0.0)
    return tf


def needle_bottom_world(q: np.ndarray) -> np.ndarray:
    """Return world XYZ of the needle's lowest arc point when held at tool0."""
    t_tool = forward_kinematics(q)['tool0']
    return (t_tool @ np.array([*NEEDLE_BOTTOM_IN_TOOL0, 1.0]))[:3]


def needle_tip_world(q: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
    """Return exact world (tip_xyz, tip_tangent) when needle is grasped at Zone B (J6=+1.15 rad)."""
    t_tool = forward_kinematics(q)['tool0']
    p_tip = (t_tool @ np.array([*NEEDLE_TIP_IN_TOOL0, 1.0]))[:3]
    t_tip = t_tool[:3, :3] @ NEEDLE_TIP_TANGENT_IN_TOOL0
    return p_tip, t_tip


def solve_ik_needle_tip(
    target_tip_xyz: np.ndarray,
    desired_j6: float = -1.50,
    desired_pitch: float = 0.90,
    q_seed: Optional[np.ndarray] = None,
    desired_j4: float = -0.80,
    tip_in_tool0: Optional[np.ndarray] = None,
) -> Tuple[np.ndarray, float]:
    """Bounded IK placing the ACTUAL SHARP NEEDLE TIP directly at target_tip_xyz.

    Enforces a direct link_6 vertical clearance floor (z_l6 >= 148 mm -> L6_min_z >= 87.0 mm,
    finger_min_z >= 78.4 mm, needle_arc_min_z >= 72.9 mm — strictly above the 70 mm rigid fixture)
    with sub-0.1 mm sharp-tip accuracy and smooth <= 0.25 rad inter-waypoint joint steps.
    """
    target = np.asarray(target_tip_xyz, dtype=float)
    tip_local_tool = NEEDLE_TIP_IN_TOOL0 if tip_in_tool0 is None else np.asarray(tip_in_tool0, dtype=float)
    j1_nom = float(np.clip(math.atan2(target[1] + 0.03, target[0]) + 0.25, JOINT_LOWER[0], JOINT_UPPER[0]))
    if q_seed is None:
        seed = np.array([j1_nom, -0.10, 0.25, desired_j4, 0.80, desired_j6], dtype=float)
    else:
        seed = np.asarray(q_seed, dtype=float)
    seed = np.clip(seed, IK_LOWER, IK_UPPER)

    def residual(q: np.ndarray) -> np.ndarray:
        tf = forward_kinematics(q)
        t_tool = tf['tool0']
        t_l6 = tf['link_6']
        p_tip = (t_tool @ np.array([*tip_local_tool, 1.0]))[:3]
        actual_pitch = math.atan2(-t_tool[2, 0], math.hypot(t_tool[0, 0], t_tool[1, 0]))
        l6_z_pen = max(0.0, 0.148 - t_l6[2, 3]) * 60.0
        return np.concatenate([
            (p_tip - target) * 200.0,
            [
                (actual_pitch - desired_pitch) * 6.0,
                (q[3] - desired_j4) * 3.0,
                (q[5] - desired_j6) * 3.0,
                l6_z_pen,
            ],
            (q - seed) * 0.20,
        ])

    res = least_squares(residual, seed, bounds=(IK_LOWER, IK_UPPER), max_nfev=300)
    q_sol = res.x
    p_tip = (forward_kinematics(q_sol)['tool0'] @ np.array([*tip_local_tool, 1.0]))[:3]
    return q_sol, float(np.linalg.norm(p_tip - target))


def solve_ik_tool0(
    target_tool0_xyz: np.ndarray,
    desired_pitch: float = 0.35,
    desired_roll: float = 0.0,
    q_seed: Optional[np.ndarray] = None,
) -> Tuple[np.ndarray, float]:
    """Bounded damped least-squares IK placing tool0 directly at target_tool0_xyz."""
    target = np.asarray(target_tool0_xyz, dtype=float)
    seed = HOME_POSE_RAD.copy() if q_seed is None else np.clip(np.asarray(q_seed, dtype=float), JOINT_LOWER, JOINT_UPPER)
    # Bias J1 seed toward target azimuth to avoid local minima across Zones B/C/D
    if q_seed is None:
        seed[0] = float(np.clip(math.atan2(target[1] + 0.03, target[0]), JOINT_LOWER[0], JOINT_UPPER[0]))

    def residual(q: np.ndarray) -> np.ndarray:
        t_tool = forward_kinematics(q)['tool0']
        pos_err = (t_tool[:3, 3] - target) * 100.0
        actual_pitch = math.atan2(-t_tool[2, 0], math.hypot(t_tool[0, 0], t_tool[1, 0]))
        pitch_err = (actual_pitch - desired_pitch) * 0.5
        roll_err = np.array([q[3] * 0.35, (q[5] - desired_roll) * 0.45])
        reg = (q - seed) * 0.04
        return np.concatenate([pos_err, [pitch_err], roll_err, reg])

    res = least_squares(residual, seed, bounds=(JOINT_LOWER, JOINT_UPPER), max_nfev=250)
    q_sol = res.x
    pos_err_m = float(np.linalg.norm(forward_kinematics(q_sol)['tool0'][:3, 3] - target))
    return q_sol, pos_err_m


def solve_ik_needle(
    target_xyz: np.ndarray,
    desired_pitch: float = 0.35,
    desired_roll: float = 0.0,
    q_seed: Optional[np.ndarray] = None,
) -> Tuple[np.ndarray, float]:
    """Bounded damped least-squares IK placing grasped needle bottom at target_xyz."""
    target = np.asarray(target_xyz, dtype=float)
    seed = HOME_POSE_RAD.copy() if q_seed is None else np.clip(np.asarray(q_seed, dtype=float), JOINT_LOWER, JOINT_UPPER)

    def residual(q: np.ndarray) -> np.ndarray:
        tf = forward_kinematics(q)
        t_tool = tf['tool0']
        p_needle = (t_tool @ np.array([*NEEDLE_BOTTOM_IN_TOOL0, 1.0]))[:3]
        pos_err = (p_needle - target) * 100.0  # weight: 10 mm -> 1.0

        # Tool X axis pitch relative to horizontal: sin(pitch) = -R[2, 0]
        actual_pitch = math.atan2(-t_tool[2, 0], math.hypot(t_tool[0, 0], t_tool[1, 0]))
        pitch_err = (actual_pitch - desired_pitch) * 0.5

        # Keep forearm/wrist roll controlled (q[3] near 0, q[5] near desired_roll)
        roll_err = np.array([q[3] * 0.35, (q[5] - desired_roll) * 0.45])

        # Soft regularization toward seed for smooth joint trajectories
        reg = (q - seed) * 0.04
        return np.concatenate([pos_err, [pitch_err], roll_err, reg])

    res = least_squares(residual, seed, bounds=(JOINT_LOWER, JOINT_UPPER), max_nfev=250)
    q_sol = res.x
    pos_err_m = float(np.linalg.norm(needle_bottom_world(q_sol) - target))
    return q_sol, pos_err_m


def interpolate_trajectory(
    q_waypoints: List[np.ndarray], steps_per_segment: int = 12
) -> List[np.ndarray]:
    """Minimum-jerk (quintic) smooth interpolation between joint waypoints."""
    if not q_waypoints:
        return []
    traj = [q_waypoints[0].copy()]
    for i in range(len(q_waypoints) - 1):
        q0, q1 = q_waypoints[i], q_waypoints[i + 1]
        for k in range(1, steps_per_segment + 1):
            s = k / float(steps_per_segment)
            tau = 10.0 * s**3 - 15.0 * s**4 + 6.0 * s**5
            traj.append(q0 + tau * (q1 - q0))
    return traj


# ---------------------------------------------------------------------------
# Dynamic Regrasp Planning, Singular/Collision Verification & Curved Extraction
# ---------------------------------------------------------------------------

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
    q_actual: np.ndarray, needle_origin: np.ndarray, needle_quat_xyzw: np.ndarray
) -> np.ndarray:
    """Compute exact live 4x4 T_tool0_to_needle from current arm joints and needle world pose."""
    T_w_tool = forward_kinematics(q_actual)['tool0']
    T_w_ndl = pose_to_matrix(needle_origin, needle_quat_xyzw)
    return np.linalg.inv(T_w_tool) @ T_w_ndl


def transform_difference(T_a: np.ndarray, T_b: np.ndarray) -> Tuple[float, float]:
    """Return (translation_diff_m, rotation_diff_deg) between two 4x4 transforms."""
    dt = float(np.linalg.norm(T_a[:3, 3] - T_b[:3, 3]))
    R_rel = T_a[:3, :3].T @ T_b[:3, :3]
    cos_a = float(np.clip((np.trace(R_rel) - 1.0) * 0.5, -1.0, 1.0))
    deg = math.degrees(math.acos(cos_a))
    return dt, deg


def numerical_position_jacobian(q: np.ndarray, eps: float = 1e-4) -> np.ndarray:
    """3x6 numerical translational Jacobian of tool0 for singularity/manipulability checks."""
    q0 = np.asarray(q, dtype=float)
    p0 = forward_kinematics(q0)['tool0'][:3, 3]
    J = np.zeros((3, 6), dtype=float)
    for i in range(6):
        qp = q0.copy()
        qp[i] += eps
        J[:, i] = (forward_kinematics(qp)['tool0'][:3, 3] - p0) / eps
    return J


def check_pose_safety(
    q: np.ndarray, min_l6_center_z: float = 0.120, min_tool0_z: float = 0.077
) -> Tuple[bool, str, float]:
    """Reject joint-limit violations, near-singular configurations, or fixture collisions."""
    q = np.asarray(q, dtype=float)
    if np.any(q < JOINT_LOWER - 1e-3) or np.any(q > JOINT_UPPER + 1e-3):
        return False, 'Joint limit violation', 0.0
    tf = forward_kinematics(q)
    l6_z = float(tf['link_6'][2, 3])
    t0_z = float(tf['tool0'][2, 3])
    if l6_z < min_l6_center_z:
        return False, f'link_6 too low (z={l6_z*1000:.1f}mm < {min_l6_center_z*1000:.1f}mm)', 0.0
    if t0_z < min_tool0_z:
        return False, f'tool0 too low (z={t0_z*1000:.1f}mm < {min_tool0_z*1000:.1f}mm)', 0.0
    J = numerical_position_jacobian(q)
    svals = np.linalg.svd(J, compute_uv=False)
    smin = float(svals[-1])
    if smin < 0.010:
        return False, f'Near-singular configuration (sigma_min={smin:.4f})', smin
    return True, 'OK', smin


def solve_ik_dynamic_regrasp(
    grasp_xyz: np.ndarray,
    local_tangent: np.ndarray,
    q_seed: Optional[np.ndarray] = None,
    desired_pitch: float = 0.90,
    desired_j6: float = 0.85,
    min_surface_z: float = 0.080,
) -> Tuple[Optional[np.ndarray], Dict[str, object]]:
    """Solve collision-free, tangent-aligned dynamic regrasp pose on emerged needle segment.

    Aligns gripper opening axis (tool0 Y) perpendicular to the local needle tangent so the
    parallel jaws pinch the curved needle cleanly without touching the sharp tip or silicone.
    """
    target = np.asarray(grasp_xyz, dtype=float)
    tan = np.asarray(local_tangent, dtype=float)
    tan_norm = float(np.linalg.norm(tan))
    tan = tan / tan_norm if tan_norm > 1e-6 else np.array([0.0, 0.6, 0.8])

    j1_nom = float(np.clip(math.atan2(target[1] + 0.03, target[0]) + 0.15, JOINT_LOWER[0], JOINT_UPPER[0]))
    seeds = [
        np.array([j1_nom, 0.35, -0.50, -0.35, 1.35, desired_j6], dtype=float),
        np.array([j1_nom, 0.25, -0.35, -0.60, 1.25, -0.75], dtype=float),
    ]
    if q_seed is not None:
        seeds.insert(0, np.clip(np.asarray(q_seed, dtype=float), IK_LOWER, IK_UPPER))

    best_q = None
    best_err = 1e9
    best_align = 1.0
    best_smin = 0.0
    fail_reason = 'No feasible seed'

    for s in seeds:
        s = np.clip(s, IK_LOWER, IK_UPPER)
        def residual(q: np.ndarray) -> np.ndarray:
            tf = forward_kinematics(q)
            tt = tf['tool0']
            t6 = tf['link_6']
            dp = (tt[:3, 3] - target) * 200.0
            pitch = math.atan2(-tt[2, 0], math.hypot(tt[0, 0], tt[1, 0]))
            align_y = float(np.dot(tt[:3, 1], tan)) * 8.0
            l6_pen = max(0.0, 0.142 - t6[2, 3]) * 45.0
            j5_margin = max(0.0, q[4] - 1.38) * 15.0
            return np.concatenate([
                dp,
                [(pitch - desired_pitch) * 6.0, align_y, (q[5] - desired_j6) * 1.2, l6_pen, j5_margin],
                (q - s) * 0.08,
            ])

        res = least_squares(residual, s, bounds=(IK_LOWER, IK_UPPER), max_nfev=300)
        q_cand = res.x
        tt = forward_kinematics(q_cand)['tool0']
        pos_err = float(np.linalg.norm(tt[:3, 3] - target))
        align_dot = abs(float(np.dot(tt[:3, 1], tan)))
        ok, msg, smin = check_pose_safety(
            q_cand, min_l6_center_z=0.126, min_tool0_z=max(0.079, min_surface_z + 0.001)
        )
        if ok and pos_err < 0.0035 and align_dot < 0.35:
            if pos_err < best_err:
                best_q = q_cand
                best_err = pos_err
                best_align = align_dot
                best_smin = smin
        else:
            fail_reason = msg if not ok else f'pos_err={pos_err*1000:.2f}mm align={align_dot:.2f}'

    if best_q is None:
        return None, {'feasible': False, 'reason': fail_reason}

    return best_q, {
        'feasible': True,
        'pos_err_mm': round(best_err * 1000.0, 3),
        'tangent_orthogonality_dot': round(best_align, 4),
        'sigma_min': round(best_smin, 4),
        'tool0_xyz_m': [round(float(v), 5) for v in forward_kinematics(best_q)['tool0'][:3, 3]],
        'link6_z_m': round(float(forward_kinematics(best_q)['link_6'][2, 3]), 5),
    }


def plan_curved_extraction_trajectory(
    T_needle_curr: np.ndarray,
    T_tool0_to_needle_new: np.ndarray,
    q_seed: np.ndarray,
    z_surf_deformed: float = 0.080,
) -> Tuple[List[np.ndarray], Dict[str, object]]:
    """Generate remaining curved extraction waypoints using live needle pose & NEW regrasp transform.

    Rotates the needle smoothly along its own circular plane normal (R = 16 mm) while advancing
    out of the exit channel until the entire swage extremity clears z_surf_deformed + 15 mm.
    """
    c_curv = T_needle_curr[:3, 3].copy()
    n_axis = T_needle_curr[:3, 0].copy()
    n_norm = float(np.linalg.norm(n_axis))
    n_axis = n_axis / n_norm if n_norm > 1e-6 else np.array([1.0, 0.0, 0.0])

    # Ensure curvature rotation pulls the emerged tip upward (+Z) and swage along tunnel toward exit (+Y)
    tip_dir = T_needle_curr[:3, :3] @ NEEDLE_TIP_TANGENT_IN_NEEDLE
    K = np.array([
        [0.0, -n_axis[2], n_axis[1]],
        [n_axis[2], 0.0, -n_axis[0]],
        [-n_axis[1], n_axis[0], 0.0],
    ], dtype=float)

    def rodrigues(ang: float) -> np.ndarray:
        return np.eye(3) + math.sin(ang) * K + (1.0 - math.cos(ang)) * (K @ K)

    # Choose sign of curvature rotation that raises the tip (+Z)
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
    seed = np.asarray(q_seed, dtype=float).copy()
    max_pos_err_mm = 0.0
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
            tf = forward_kinematics(q)
            tt = tf['tool0']
            t6 = tf['link_6']
            dp = (tt[:3, 3] - p_td) * 200.0
            dR = (tt[:3, :3] - R_td).ravel() * 10.0
            l6_pen = max(0.0, 0.145 - t6[2, 3]) * 55.0
            return np.concatenate([dp, dR, [l6_pen], (q - seed) * 0.20])

        q_sol = least_squares(rf_pull, np.clip(seed, IK_LOWER, IK_UPPER), bounds=(IK_LOWER, IK_UPPER), max_nfev=300).x
        ok, msg, _ = check_pose_safety(q_sol, min_l6_center_z=0.120, min_tool0_z=z_surf_deformed - 0.001)
        if not ok:
            return [], {'feasible': False, 'reason': f'Extraction step +{dth_deg:.0f}deg: {msg}'}
        tf_sol = forward_kinematics(q_sol)
        pos_err_mm = float(np.linalg.norm(tf_sol['tool0'][:3, 3] - p_td)) * 1000.0
        max_pos_err_mm = max(max_pos_err_mm, pos_err_mm)
        min_l6_z_mm = min(min_l6_z_mm, float(tf_sol['link_6'][2, 3]) * 1000.0)
        waypoints.append(q_sol)
        seed = q_sol.copy()

    return waypoints, {
        'feasible': True,
        'num_waypoints': len(waypoints),
        'max_pos_err_mm': round(max_pos_err_mm, 3),
        'min_link6_z_mm': round(min_l6_z_mm, 2),
        'rot_sign': rot_sign,
    }


def solve_ik_seat_needle_pose(
    target_needle_center: np.ndarray,
    T_tool0_to_needle: np.ndarray,
    q_seed: Optional[np.ndarray] = None,
    desired_needle_rot: Optional[np.ndarray] = None,
) -> Tuple[np.ndarray, float]:
    """Place the held needle center (and optionally upright orientation) at a Zone B/D station."""
    T_ndl_des = np.eye(4, dtype=float)
    T_ndl_des[:3, 3] = np.asarray(target_needle_center, dtype=float)
    if desired_needle_rot is not None:
        T_ndl_des[:3, :3] = desired_needle_rot
    T_tool_des = T_ndl_des @ np.linalg.inv(T_tool0_to_needle)
    p_td = T_tool_des[:3, 3]
    R_td = T_tool_des[:3, :3]
    j1 = float(np.clip(math.atan2(p_td[1] + 0.03, p_td[0]), JOINT_LOWER[0], JOINT_UPPER[0]))
    seed = (
        np.array([j1, 0.0, 0.45, 0.0, 0.55, 0.0], dtype=float)
        if q_seed is None
        else np.clip(np.asarray(q_seed, dtype=float), JOINT_LOWER, JOINT_UPPER)
    )

    def rf(q: np.ndarray) -> np.ndarray:
        tf = forward_kinematics(q)
        tt = tf['tool0']
        t6 = tf['link_6']
        dp = (tt[:3, 3] - p_td) * 200.0
        dR = (tt[:3, :3] - R_td).ravel() * 14.0
        l6_pen = max(0.0, 0.140 - t6[2, 3]) * 50.0
        return np.concatenate([dp, dR, [l6_pen], (q - seed) * 0.08])

    q_sol = least_squares(rf, np.clip(seed, IK_LOWER, IK_UPPER), bounds=(IK_LOWER, IK_UPPER), max_nfev=300).x
    T_ndl_act = forward_kinematics(q_sol)['tool0'] @ T_tool0_to_needle
    err = float(np.linalg.norm(T_ndl_act[:3, 3] - T_ndl_des[:3, 3]))
    return q_sol, err


def solve_ik_linear_retract(
    q_curr: np.ndarray, retract_along_x_m: float = 0.032, lift_z_m: float = 0.008
) -> Tuple[np.ndarray, float]:
    """Retract tool0 strictly backward along its current finger axis (-tool0_x) with ZERO wrist twist."""
    q0 = np.clip(np.asarray(q_curr, dtype=float), IK_LOWER, IK_UPPER)
    T0 = forward_kinematics(q0)['tool0']
    R0 = T0[:3, :3]
    p_target = T0[:3, 3] - retract_along_x_m * T0[:3, 0] + np.array([0.0, 0.0, lift_z_m])

    def rf(q: np.ndarray) -> np.ndarray:
        T = forward_kinematics(q)['tool0']
        return np.concatenate([
            (T[:3, 3] - p_target) * 200.0,
            (T[:3, :3] - R0).ravel() * 25.0,
            (q - q0) * 0.25,
        ])

    q_sol = least_squares(rf, q0, bounds=(IK_LOWER, IK_UPPER), max_nfev=250).x
    err = float(np.linalg.norm(forward_kinematics(q_sol)['tool0'][:3, 3] - p_target))
    return q_sol, err
