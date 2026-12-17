#!/usr/bin/env python3
"""SURGISUTURE AI — 4-DOF Workspace, Reachability, Singularity & Suturing Feasibility Analysis.

Computes exact quantitative metrics and publication-quality matplotlib plots for:
  1. 4-DOF reachable X-Z cross-section & X-Y footprint at z = 0.080 m (silicone plane)
     vs historical 6-DOF maximum reach (570.8 mm).
  2. Coupled 4-DOF TCP pitch (`theta_pitch = q2 + q3`) and translational manipulability
     (`sigma_min_pos`) across radial distance at z = 0.080 m.
  3. Workstation Zone A / B / C / D reachability comparison:
       - Legacy 6-DOF Zone C (`X = 0.335..0.375 m, Y = -0.040..-0.020 m, Z = 0.080 m`)
       - Proposed 4-DOF Zone C (`X = 0.210..0.250 m, Y = -0.040..-0.020 m, Z = 0.080 m`)
  4. Quantitative 13/15-stage simulated suturing feasibility audit (reporting honest pass/fail
     and exact orientation shortfalls caused by removing J4 and J5).

Outputs:
  - reports/4dof_migration/workspace_analysis.json
  - reports/4dof_migration/fig_4dof_workspace_xz_xy.png
  - reports/4dof_migration/fig_4dof_pitch_manipulability.png
"""

from __future__ import annotations

import json
import math
import os
import sys
from typing import Dict, List

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

_WS_ROOT = os.path.dirname(os.path.dirname(os.path.realpath(__file__)))
_SIM_PY = os.path.join(_WS_ROOT, 'src', 'surgisuture_simulation', 'surgisuture_simulation')
if _SIM_PY not in sys.path:
    sys.path.insert(0, _SIM_PY)

import kinematics as kin  # noqa: E402

OUT_DIR = os.path.join(_WS_ROOT, 'reports', '4dof_migration')


def analyze_workspace() -> Dict[str, object]:
    os.makedirs(OUT_DIR, exist_ok=True)

    # 1. Sample 4-DOF X-Z workspace at y = -0.060 m (aligned with J3_Y_OFF -> q1 = 0 plane)
    xs_grid = np.linspace(0.02, 0.43, 83)
    zs_grid = np.linspace(0.00, 0.55, 111)
    reach_xz = np.zeros((len(zs_grid), len(xs_grid)), dtype=float)
    pitch_xz = np.full((len(zs_grid), len(xs_grid)), np.nan, dtype=float)
    smin_xz = np.full((len(zs_grid), len(xs_grid)), np.nan, dtype=float)

    for iz, z in enumerate(zs_grid):
        for ix, x in enumerate(xs_grid):
            branches = kin.analytical_4dof_ik_branches(np.array([x, -0.060, z]), desired_roll=0.0)
            if branches:
                # Pick elbow-up (positive downward pitch preferred)
                best = max(branches, key=lambda b: float(b['pitch_rad']))
                reach_xz[iz, ix] = 1.0
                pitch_xz[iz, ix] = math.degrees(float(best['pitch_rad']))
                smin_xz[iz, ix] = float(best['sigma_min_pos'])

    # 2. Sample X-Y footprint at silicone plane z = 0.080 m
    xy_x = np.linspace(-0.05, 0.42, 95)
    xy_y = np.linspace(-0.38, 0.38, 153)
    pitch_xy = np.full((len(xy_y), len(xy_x)), np.nan, dtype=float)
    smin_xy = np.full((len(xy_y), len(xy_x)), np.nan, dtype=float)

    for iy, y in enumerate(xy_y):
        for ix, x in enumerate(xy_x):
            branches = kin.analytical_4dof_ik_branches(np.array([x, y, 0.080]), desired_roll=0.0)
            if branches:
                best = max(branches, key=lambda b: float(b['pitch_rad']))
                pitch_xy[iy, ix] = math.degrees(float(best['pitch_rad']))
                smin_xy[iy, ix] = float(best['sigma_min_pos'])

    # 3. Radial sweep along y = -0.030 m, z = 0.080 m (silicone incision centerline)
    r_sweep = np.linspace(0.08, 0.41, 133)
    r_vals, p_up_deg, p_dn_deg, smin_up, l6z_up = [], [], [], [], []
    for xv in r_sweep:
        branches = kin.analytical_4dof_ik_branches(np.array([xv, -0.030, 0.080]), desired_roll=0.0)
        if not branches:
            continue
        r_vals.append(float(xv))
        up = [b for b in branches if b['branch'] == 'elbow_up']
        dn = [b for b in branches if b['branch'] == 'elbow_down']
        b_up = up[0] if up else branches[0]
        p_up_deg.append(math.degrees(float(b_up['pitch_rad'])))
        smin_up.append(float(b_up['sigma_min_pos']))
        l6z_up.append(float(b_up['link6_z_m']) * 1000.0)
        p_dn_deg.append(math.degrees(float(dn[0]['pitch_rad'])) if dn else float('nan'))

    # 4. Evaluate Workstation Zones (Legacy 6-DOF vs Proposed 4-DOF compact layout)
    legacy_points = {
        'zone_b_holder_grasp': np.array([0.310, 0.165 - 0.004141, 0.106 - 0.015455]),
        'zone_c_pair0_entry': np.array([0.335, -0.040, 0.080]),
        'zone_c_pair0_exit':  np.array([0.335, -0.020, 0.080]),
        'zone_c_pair1_entry': np.array([0.355, -0.040, 0.080]),
        'zone_c_pair1_exit':  np.array([0.355, -0.020, 0.080]),
        'zone_c_pair2_entry': np.array([0.375, -0.040, 0.080]),
        'zone_c_pair2_exit':  np.array([0.375, -0.020, 0.080]),
        'zone_d_reposition':  np.array([0.280, -0.195 - 0.004141, 0.106 - 0.015455]),
    }
    proposed_4dof_points = {
        'zone_b_holder_grasp': np.array([0.215, 0.115 - 0.004141, 0.106 - 0.015455]),
        'zone_c_pair0_entry': np.array([0.215, -0.040, 0.080]),
        'zone_c_pair0_exit':  np.array([0.215, -0.020, 0.080]),
        'zone_c_pair1_entry': np.array([0.235, -0.040, 0.080]),
        'zone_c_pair1_exit':  np.array([0.235, -0.020, 0.080]),
        'zone_c_pair2_entry': np.array([0.255, -0.040, 0.080]),
        'zone_c_pair2_exit':  np.array([0.255, -0.020, 0.080]),
        'zone_d_reposition':  np.array([0.200, -0.155 - 0.004141, 0.106 - 0.015455]),
    }

    def _eval_points(pts: Dict[str, np.ndarray]) -> Dict[str, object]:
        out: Dict[str, object] = {}
        for name, xyz in pts.items():
            q_sol, info = kin.solve_ik_4dof_task_constrained(
                xyz, desired_roll=0.0, desired_pitch=0.80, check_safety=False
            )
            if q_sol is None:
                out[name] = {'reachable': False, 'reason': info['reason'], 'xyz_m': xyz.round(4).tolist()}
            else:
                ok_safe, safe_msg, _ = kin.check_pose_safety(
                    q_sol, min_l6_center_z=0.115, min_tool0_z=0.075
                )
                out[name] = {
                    'reachable': True,
                    'safe_clearance': ok_safe,
                    'safety_note': safe_msg,
                    'xyz_m': xyz.round(4).tolist(),
                    'q_rad': [round(float(v), 4) for v in q_sol],
                    'coupled_pitch_deg': info['actual_pitch_deg'],
                    'link6_z_mm': round(float(info['link6_z_m']) * 1000.0, 2),
                    'sigma_min_pos': info['sigma_min_pos'],
                    'branch': info['branch'],
                }
        return out

    legacy_eval = _eval_points(legacy_points)
    proposed_eval = _eval_points(proposed_4dof_points)

    # 5. Evaluate all 13 logical suturing mission stages in 4-DOF on Legacy vs Proposed Zone C
    def _eval_mission(layout_name: str, pts: Dict[str, np.ndarray]) -> List[Dict[str, object]]:
        stages: List[Dict[str, object]] = []

        # 1. HOME
        ok_h, msg_h, s_h = kin.check_pose_safety(kin.HOME_POSE_RAD)
        stages.append({'stage': 'HOME', 'feasible': ok_h, 'note': f'{msg_h} (sigma_min={s_h:.4f})'})

        # 2. APPROACH_NEEDLE_HOLDER
        q_ah, info_ah = kin.solve_ik_4dof_task_constrained(
            pts['zone_b_holder_grasp'] + np.array([0.0, 0.0, 0.052]),
            desired_roll=kin.GRASP_ROLL_ZONE_B, desired_pitch=kin.GRASP_PITCH_ZONE_BD, check_safety=True,
        )
        stages.append({'stage': 'APPROACH_NEEDLE_HOLDER', 'feasible': bool(info_ah['feasible']), 'note': str(info_ah.get('reason', 'OK')) + (f" pitch={info_ah.get('actual_pitch_deg')}deg" if info_ah['feasible'] else '')})

        # 3. GRASP_NEEDLE
        q_gn, info_gn = kin.solve_ik_4dof_task_constrained(
            pts['zone_b_holder_grasp'],
            desired_roll=kin.GRASP_ROLL_ZONE_B, desired_pitch=kin.GRASP_PITCH_ZONE_BD,
            min_l6_center_z=0.115, min_tool0_z=0.075, check_safety=True,
        )
        stages.append({'stage': 'GRASP_NEEDLE', 'feasible': bool(info_gn['feasible']), 'note': str(info_gn.get('reason', 'OK')) + (f" pitch={info_gn.get('actual_pitch_deg')}deg l6z={float(info_gn['link6_z_m'])*1000:.1f}mm" if info_gn['feasible'] else '')})

        # 4. APPROACH_ENTRY (pair 0 hover +25mm)
        q_ae, info_ae = kin.solve_ik_4dof_task_constrained(
            pts['zone_c_pair0_entry'] + np.array([0.0, 0.0, 0.025]),
            desired_roll=kin.GRASP_ROLL_ZONE_B, desired_pitch=0.85, check_safety=True,
        )
        stages.append({'stage': 'APPROACH_ENTRY', 'feasible': bool(info_ae['feasible']), 'note': str(info_ae.get('reason', 'OK')) + (f" pitch={info_ae.get('actual_pitch_deg')}deg" if info_ae['feasible'] else '')})

        # 5. ALIGN_NEEDLE (requires downward pitch >= 42 deg so link_6 clears silicone pad >= 118mm)
        q_al, info_al = kin.solve_ik_4dof_task_constrained(
            pts['zone_c_pair0_entry'] + np.array([0.0, 0.0, 0.012]),
            desired_roll=kin.GRASP_ROLL_ZONE_B, desired_pitch=math.radians(50.0),
            max_pitch_err_rad=math.radians(15.0), min_l6_center_z=0.118, check_safety=True,
        )
        stages.append({'stage': 'ALIGN_NEEDLE', 'feasible': bool(info_al['feasible']), 'note': str(info_al.get('reason', 'OK')) + (f" pitch={info_al.get('actual_pitch_deg')}deg" if info_al['feasible'] else '')})

        # 6. EXECUTE_FIRST_PENETRATION (sweep J6 across entry -> bottom -> exit)
        entry_p = pts['zone_c_pair0_entry']
        exit_p = pts['zone_c_pair0_exit']
        mid_bite = 0.5 * (entry_p + exit_p) + np.array([0.0, 0.0, -0.004])
        q_pen1, err_p1 = kin.solve_ik_needle_tip(entry_p, desired_j6=1.10, desired_pitch=0.85)
        q_pen2, err_p2 = kin.solve_ik_needle_tip(mid_bite, desired_j6=0.25, desired_pitch=0.85, q_seed=q_pen1)
        q_pen3, err_p3 = kin.solve_ik_needle_tip(exit_p + np.array([0.0, 0.0, 0.008]), desired_j6=-0.55, desired_pitch=0.85, q_seed=q_pen2)
        pen_checks = [
            kin.check_pose_safety(qq, min_l6_center_z=0.118, min_tool0_z=0.075)
            for qq in (q_pen1, q_pen2, q_pen3)
        ]
        ok_pen = (max(err_p1, err_p2, err_p3) < 0.003) and all(c[0] for c in pen_checks)
        min_l6_pen = min(kin.forward_kinematics(qq)['link_6'][2, 3] * 1000.0 for qq in (q_pen1, q_pen2, q_pen3))
        min_t0_pen = min(kin.forward_kinematics(qq)['tool0'][2, 3] * 1000.0 for qq in (q_pen1, q_pen2, q_pen3))
        pen_fail_msgs = [c[1] for c in pen_checks if not c[0]]
        stages.append({
            'stage': 'EXECUTE_FIRST_PENETRATION',
            'feasible': ok_pen,
            'note': (
                f'max_tip_err={max(err_p1, err_p2, err_p3)*1000:.2f}mm, '
                f'min_l6_z={min_l6_pen:.1f}mm, min_tool0_z={min_t0_pen:.1f}mm'
                + (f' | FAIL: {"; ".join(pen_fail_msgs)}' if pen_fail_msgs else '')
            ),
        })

        # 7. DETECT_NEEDLE_EMERGENCE (geometric/FEM sensing check, independent of arm DOF if penetration succeeded)
        stages.append({'stage': 'DETECT_NEEDLE_EMERGENCE', 'feasible': ok_pen, 'note': 'FEM/vision emergence check' if ok_pen else 'Blocked by penetration shortfall'})

        # 8. RELEASE_NEEDLE (open gripper jaws in-place)
        stages.append({'stage': 'RELEASE_NEEDLE', 'feasible': ok_pen, 'note': 'Independent gripper actuator opens jaws'})

        # 9. REPOSITION_GRIPPER (linear retract + approach exit side)
        q_ret, err_ret = kin.solve_ik_linear_retract(q_pen3, retract_along_x_m=0.030, lift_z_m=0.010)
        ok_ret, msg_ret, _ = kin.check_pose_safety(q_ret, min_l6_center_z=0.118, min_tool0_z=0.075)
        stages.append({'stage': 'REPOSITION_GRIPPER', 'feasible': ok_ret and err_ret < 0.003, 'note': f'retract_err={err_ret*1000:.2f}mm ({msg_ret})'})

        # 10. REGRASP_NEEDLE (dynamic tangent-aligned regrasp at emerged exit segment)
        emerged_xyz = exit_p + np.array([0.0, 0.003, 0.012])
        q_rg, info_rg = kin.solve_ik_dynamic_regrasp(
            emerged_xyz, np.array([0.0, 0.60, 0.80]), q_seed=q_ret, desired_pitch=0.85
        )
        stages.append({'stage': 'REGRASP_NEEDLE', 'feasible': bool(info_rg['feasible']), 'note': str(info_rg.get('reason', 'OK')) if not info_rg['feasible'] else f"err={info_rg['pos_err_mm']}mm align_dot={info_rg['tangent_orthogonality_dot']} pitch={info_rg['actual_pitch_deg']}deg"})

        # 11. COMPLETE_PAIR (curved extraction pulling swage cleanly along needle arc)
        if q_rg is not None:
            T_ndl_curr = np.eye(4)
            T_ndl_curr[:3, 3] = exit_p + np.array([0.0, -0.005, 0.014])
            T_t2n = np.linalg.inv(kin.forward_kinematics(q_rg)['tool0']) @ T_ndl_curr
            wps, info_ext = kin.plan_curved_extraction_trajectory(T_ndl_curr, T_t2n, q_rg, z_surf_deformed=0.080)
            stages.append({'stage': 'COMPLETE_PAIR', 'feasible': bool(info_ext['feasible']), 'note': str(info_ext.get('reason', 'OK')) if not info_ext['feasible'] else f"max_pos_err={info_ext['max_pos_err_mm']}mm max_rot_err={info_ext['max_rot_err_deg']}deg"})
        else:
            stages.append({'stage': 'COMPLETE_PAIR', 'feasible': False, 'note': 'Blocked by infeasible REGRASP_NEEDLE'})

        # 12. APPROACH_NEXT_PAIR (pair 1 entry hover)
        q_np, info_np = kin.solve_ik_4dof_task_constrained(
            pts['zone_c_pair1_entry'] + np.array([0.0, 0.0, 0.025]),
            desired_roll=kin.GRASP_ROLL_ZONE_B, desired_pitch=0.85, check_safety=True,
        )
        stages.append({'stage': 'APPROACH_NEXT_PAIR', 'feasible': bool(info_np['feasible']), 'note': str(info_np.get('reason', 'OK')) + (f" pitch={info_np.get('actual_pitch_deg')}deg" if info_np['feasible'] else '')})

        # 13. RETURN_HOME
        stages.append({'stage': 'RETURN_HOME', 'feasible': ok_h, 'note': msg_h})
        return stages

    mission_legacy = _eval_mission('legacy_6dof_workstation', legacy_points)
    mission_proposed = _eval_mission('proposed_4dof_workstation', proposed_4dof_points)

    # Compute exact reach envelope summary
    max_reach_3d_m = kin.L2_UPPER + kin.L_FOREARM_TCP_NOMINAL  # 0.394795 m from shoulder
    max_xy_with_offset_m = math.hypot(max_reach_3d_m, abs(kin.J3_Y_OFF))  # 0.399328 m from base Z
    max_x_at_z80_m = max(r_vals) if r_vals else 0.0
    min_x_at_z80_m = min(r_vals) if r_vals else 0.0

    # --- Plot 1: X-Z & X-Y Reachable Workspace Maps ---
    fig, axes = plt.subplots(1, 2, figsize=(13.0, 5.4), dpi=160)

    # Left: X-Z cross section colored by coupled pitch
    im1 = axes[0].pcolormesh(xs_grid * 1000.0, zs_grid * 1000.0, pitch_xz, shading='auto', cmap='viridis')
    axes[0].axhline(80.0, color='#ef4444', linestyle='--', linewidth=1.3, label='Silicone surface (z = 80 mm)')
    axes[0].scatter([350.0], [80.0], color='#dc2626', marker='x', s=75, linewidths=2.2, label='Legacy Zone C (X=350 mm)')
    axes[0].scatter([235.0], [80.0], color='#22c55e', marker='o', s=65, edgecolor='black', label='Proposed 4-DOF Zone C (X=235 mm)')
    th_arc = np.linspace(-math.pi / 2, math.pi / 2, 200)
    axes[0].plot(
        max_reach_3d_m * 1000.0 * np.cos(th_arc),
        135.0 + max_reach_3d_m * 1000.0 * np.sin(th_arc),
        color='#111827', linestyle=':', linewidth=1.2, label=f'4-DOF outer shell ({max_reach_3d_m*1000:.1f} mm)'
    )
    axes[0].set_xlabel('X in base_link (mm)')
    axes[0].set_ylabel('Z in base_link (mm)')
    axes[0].set_title('4-DOF Reachable X-Z Workspace (Y = -60 mm)\nColor = Coupled TCP Pitch q2 + q3 (deg)')
    axes[0].set_xlim(0, 440)
    axes[0].set_ylim(0, 540)
    axes[0].grid(True, alpha=0.3)
    axes[0].legend(loc='upper right', fontsize=8)
    cb1 = fig.colorbar(im1, ax=axes[0], shrink=0.9)
    cb1.set_label('Coupled Pitch (deg, + = downward)')

    # Right: X-Y footprint at z = 80 mm
    im2 = axes[1].pcolormesh(xy_x * 1000.0, xy_y * 1000.0, pitch_xy, shading='auto', cmap='viridis')
    axes[1].scatter(
        [335, 355, 375], [-30, -30, -30], color='#dc2626', marker='x', s=65, linewidths=2.0, label='Legacy Zone C pairs'
    )
    axes[1].scatter(
        [215, 235, 255], [-30, -30, -30], color='#22c55e', marker='o', s=55, edgecolor='black', label='Proposed 4-DOF Zone C pairs'
    )
    axes[1].scatter([310, 280], [165, -195], color='#f97316', marker='^', s=55, label='Legacy Zones B / D')
    axes[1].scatter([215, 200], [115, -155], color='#06b6d4', marker='s', s=55, edgecolor='black', label='Proposed Zones B / D')
    axes[1].set_xlabel('X in base_link (mm)')
    axes[1].set_ylabel('Y in base_link (mm)')
    axes[1].set_title('4-DOF Horizontal Footprint at Silicone Plane (Z = 80 mm)\nColor = Coupled TCP Pitch (deg)')
    axes[1].set_aspect('equal', adjustable='box')
    axes[1].set_xlim(-40, 420)
    axes[1].set_ylim(-360, 360)
    axes[1].grid(True, alpha=0.3)
    axes[1].legend(loc='upper left', fontsize=8)
    cb2 = fig.colorbar(im2, ax=axes[1], shrink=0.9)
    cb2.set_label('Coupled Pitch (deg)')

    fig.tight_layout()
    fig1_path = os.path.join(OUT_DIR, 'fig_4dof_workspace_xz_xy.png')
    fig.savefig(fig1_path, dpi=160)
    plt.close(fig)

    # --- Plot 2: Coupled Pitch, link_6 Clearance & Manipulability vs Radial X (z = 80 mm) ---
    fig2, ax1 = plt.subplots(figsize=(10.5, 4.8), dpi=160)
    r_mm = np.array(r_vals) * 1000.0
    ax1.plot(r_mm, p_up_deg, color='#2563eb', linewidth=2.2, label='Coupled TCP Pitch q2+q3 (elbow-up, deg)')
    ax1.plot(r_mm, l6z_up, color='#059669', linewidth=2.0, linestyle='--', label='link_6 wrist height Z (mm)')
    ax1.axhline(118.0, color='#059669', linestyle=':', linewidth=1.1, label='Min safe link_6 Z clearance (118 mm)')
    ax1.axvspan(210.0, 260.0, color='#22c55e', alpha=0.14, label='Proposed 4-DOF Zone C (210–260 mm)')
    ax1.axvspan(335.0, 375.0, color='#ef4444', alpha=0.14, label='Legacy 6-DOF Zone C (335–375 mm)')
    ax1.set_xlabel('Target X along Silicone Incision Centerline (mm) at Y = -30 mm, Z = 80 mm')
    ax1.set_ylabel('Pitch (deg) / link_6 Height (mm)')
    ax1.grid(True, alpha=0.3)

    ax2 = ax1.twinx()
    ax2.plot(r_mm, smin_up, color='#d97706', linewidth=2.0, label='Translational sigma_min (m/rad)')
    ax2.axhline(0.015, color='#dc2626', linestyle='-.', linewidth=1.0, label='Singularity threshold (0.015)')
    ax2.set_ylabel('Minimum Singular Value sigma_min_pos (m/rad)', color='#b45309')
    ax2.tick_params(axis='y', labelcolor='#b45309')

    lines1, labels1 = ax1.get_legend_handles_labels()
    lines2, labels2 = ax2.get_legend_handles_labels()
    ax1.legend(lines1 + lines2, labels1 + labels2, loc='lower left', fontsize=8)
    ax1.set_title('SURGISUTURE AI 4-DOF — Coupled Pitch, Wrist Clearance & Manipulability vs Reach (Z = 80 mm)')
    fig2.tight_layout()
    fig2_path = os.path.join(OUT_DIR, 'fig_4dof_pitch_manipulability.png')
    fig2.savefig(fig2_path, dpi=160)
    plt.close(fig2)

    home_tf = kin.forward_kinematics(kin.HOME_POSE_RAD)
    home_manip = kin.compute_manipulability(kin.HOME_POSE_RAD)

    summary = {
        'architecture': 'surgisuture_4dof',
        'active_arm_joints': kin.JOINT_NAMES,
        'jacobian_shape': [6, 4],
        'link_geometry_m': {
            'J1_Z': kin.J1_Z,
            'L2_UPPER': kin.L2_UPPER,
            'J3_Y_OFF': kin.J3_Y_OFF,
            'L3_TO_J6': kin.L3_TO_J6,
            'J6_ADAPTER_LENGTH_M': kin.DEFAULT_J6_ADAPTER_LENGTH_M,
            'J6_TO_TCP': kin.J6_TO_TCP,
            'L_FOREARM_TCP': kin.L_FOREARM_TCP_NOMINAL,
        },
        'reach_envelope_mm': {
            'max_3d_from_shoulder_mm': round(max_reach_3d_m * 1000.0, 2),
            'max_xy_from_base_z_mm': round(max_xy_with_offset_m * 1000.0, 2),
            'legacy_6dof_max_3d_mm': 570.80,
            'reach_reduction_mm': round(570.80 - max_reach_3d_m * 1000.0, 2),
            'min_x_at_z80_y_neg30_mm': round(min_x_at_z80_m * 1000.0, 2),
            'max_x_at_z80_y_neg30_mm': round(max_x_at_z80_m * 1000.0, 2),
        },
        'home_pose': {
            'q_rad': [round(float(v), 4) for v in kin.HOME_POSE_RAD],
            'tool0_xyz_m': [round(float(v), 5) for v in home_tf['tool0'][:3, 3]],
            'link6_z_m': round(float(home_tf['link_6'][2, 3]), 5),
            'pitch_deg': round(math.degrees(kin.tcp_pitch_rad(home_tf['tool0'])), 2),
            'sigma_min_pos': round(home_manip['sigma_min_pos'], 5),
            'sigma_min_spatial': round(home_manip['sigma_min_spatial'], 5),
        },
        'legacy_workstation_eval': legacy_eval,
        'proposed_4dof_workstation_eval': proposed_eval,
        'suturing_mission_13_stage_feasibility': {
            'legacy_workstation': {
                'passed_stages': sum(1 for s in mission_legacy if s['feasible']),
                'total_stages': len(mission_legacy),
                'stages': mission_legacy,
            },
            'proposed_4dof_workstation': {
                'passed_stages': sum(1 for s in mission_proposed if s['feasible']),
                'total_stages': len(mission_proposed),
                'stages': mission_proposed,
            },
        },
        'figures': {
            'workspace_xz_xy': fig1_path,
            'pitch_manipulability': fig2_path,
        },
    }

    json_path = os.path.join(OUT_DIR, 'workspace_analysis.json')
    with open(json_path, 'w', encoding='utf-8') as f:
        json.dump(summary, f, indent=2)

    print(f'Saved workspace summary -> {json_path}')
    print(f'Max 4-DOF reach: {summary["reach_envelope_mm"]}')
    print(f'HOME pose: {summary["home_pose"]}')
    print(
        f'Mission feasibility (Legacy Zone C): '
        f'{summary["suturing_mission_13_stage_feasibility"]["legacy_workstation"]["passed_stages"]}/13'
    )
    for st in mission_legacy:
        print(f"  [LEGACY]   {st['stage']:26s} -> {'PASS' if st['feasible'] else 'FAIL'} | {st['note']}")
    print(
        f'Mission feasibility (Proposed 4-DOF Zone C): '
        f'{summary["suturing_mission_13_stage_feasibility"]["proposed_4dof_workstation"]["passed_stages"]}/13'
    )
    for st in mission_proposed:
        print(f"  [PROPOSED] {st['stage']:26s} -> {'PASS' if st['feasible'] else 'FAIL'} | {st['note']}")
    return summary


if __name__ == '__main__':
    analyze_workspace()
