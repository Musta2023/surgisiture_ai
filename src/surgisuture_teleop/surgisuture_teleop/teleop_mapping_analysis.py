#!/usr/bin/env python3
"""SURGISUTURE AI — 3-DOF Master-Slave Angular Mapping & 12-Plot Diagnostic Analysis Tool.

Generates all 12 experimental plots specified in Section 17 from recorded 3-DOF CSV logs
(supports both legacy 42-column logs and upgraded Section 15 diagnostic CSV logs, plus
optional Before-vs-After comparison against a baseline CSV):

  01. Master articulation angle vs Slave articulation angle
  02. Master displacement vs Slave displacement
  03. Unclamped servo target vs Clamped servo target
  04. Requested target vs S-Curve setpoint vs Measured shaft position
  05. Master-Slave motion gain per articulation
  06. Servo shaft and articulation velocities
  07. Joint tracking error (shaft & articulation)
  08. Saturation events timeline
  09. Controller state and fault timeline
  10. Command reception frequency
  11. Communication latency / command age
  12. Before-and-after Master-Slave tracking comparison
"""

from __future__ import annotations

import argparse
import csv
import math
import os
from typing import Dict, List, Optional, Tuple

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

GEAR_RATIOS_CAD = [1.0, 4.0, 7.0]
DIRS_CAD = [1.0, 1.0, -1.0]
STATE_MAP = {
    'BOOT': 0, 'HARDWARE_CHECK': 1, 'DISARMED': 2, 'READ_CURRENT_POSE': 3,
    'CALIBRATION': 4, 'HOME_CAPTURED': 5, 'WAIT_FOR_ARMING': 6, 'ARMING': 7,
    'READY': 8, 'TELEOPERATION': 9, 'PAUSED': 10, 'FAULT': 11, 'ESTOP': 12,
}


def _fcol(rows: List[Dict[str, str]], key: str) -> np.ndarray:
    out = np.full(len(rows), np.nan, dtype=float)
    for i, r in enumerate(rows):
        v = r.get(key, '')
        if v not in ('', 'None', 'nan', 'NAN'):
            try:
                out[i] = float(v)
            except ValueError:
                pass
    return out


def _load_session(path: str) -> Tuple[List[Dict[str, str]], Dict[str, np.ndarray]]:
    with open(path, 'r', encoding='utf-8') as f:
        rows = list(csv.DictReader(f))
    if not rows:
        raise ValueError(f'Empty CSV: {path}')
    t = _fcol(rows, 'elapsed_s')
    if np.all(np.isnan(t)):
        t = _fcol(rows, 'wall_time_s')
    t = t - np.nanmin(t)

    data: Dict[str, np.ndarray] = {
        't': t,
        'wall': _fcol(rows, 'wall_time_s'),
        'state_id': np.array([STATE_MAP.get(r.get('safety_state', ''), -1) for r in rows], dtype=float),
        'fault_int': np.array([int(r.get('fault_mask', '0x0'), 0) for r in rows], dtype=float),
        'cmd_age_ms': _fcol(rows, 'cmd_age_ms'),
    }

    for j_idx, j in enumerate((1, 2, 3)):
        r_cad = GEAR_RATIOS_CAD[j_idx]
        d_cad = DIRS_CAD[j_idx]
        m_rel = _fcol(rows, f'j{j}_master_rel_deg')
        s_home = _fcol(rows, f'j{j}_slave_home_deg')
        s_req = _fcol(rows, f'j{j}_requested_deg')
        s_sp = _fcol(rows, f'j{j}_ramped_setpoint_deg')
        s_meas = _fcol(rows, f'j{j}_measured_deg')
        s_vel = _fcol(rows, f'j{j}_vel_deg_s')
        s_terr = _fcol(rows, f'j{j}_tracking_err_deg')

        # Unclamped servo target (recorded directly in upgraded CSV, or reconstructed for legacy CSV)
        s_uncl = _fcol(rows, f'j{j}_unclamped_servo_deg')
        if np.all(np.isnan(s_uncl)):
            s_uncl = s_home + d_cad * r_cad * m_rel

        # Robot articulation displacement (deg) from HOME = (servo_meas - servo_home) / gear_ratio
        j_disp = (s_meas - s_home) / r_cad
        j_req_disp = (s_req - s_home) / r_cad
        j_vel = _fcol(rows, f'j{j}_joint_vel_deg_s')
        if np.all(np.isnan(j_vel)):
            j_vel = s_vel / r_cad
        j_terr = _fcol(rows, f'j{j}_joint_tracking_err_deg')
        if np.all(np.isnan(j_terr)):
            j_terr = s_terr / r_cad

        sat_str = [r.get(f'j{j}_sat_reason', '') for r in rows]
        sat_flag = np.array([
            1.0 if (s not in ('', 'NONE') or (math.isfinite(s_uncl[k]) and math.isfinite(s_req[k]) and abs(s_uncl[k] - s_req[k]) > 0.25))
            else 0.0
            for k, s in enumerate(sat_str)
        ])

        data[f'j{j}_m_rel'] = m_rel
        data[f'j{j}_s_home'] = s_home
        data[f'j{j}_s_uncl'] = s_uncl
        data[f'j{j}_s_req'] = s_req
        data[f'j{j}_s_sp'] = s_sp
        data[f'j{j}_s_meas'] = s_meas
        data[f'j{j}_j_disp'] = j_disp
        data[f'j{j}_j_req_disp'] = j_req_disp
        data[f'j{j}_s_vel'] = s_vel
        data[f'j{j}_j_vel'] = j_vel
        data[f'j{j}_s_terr'] = s_terr
        data[f'j{j}_j_terr'] = j_terr
        data[f'j{j}_sat'] = sat_flag

    return rows, data


def generate_12_plots(
    csv_path: str,
    out_dir: str,
    prefix: str,
    before_csv: Optional[str] = None,
) -> List[str]:
    os.makedirs(out_dir, exist_ok=True)
    _, d = _load_session(csv_path)
    t = d['t']
    tele_mask = d['state_id'] == STATE_MAP['TELEOPERATION']
    generated: List[str] = []

    def _save(fig: plt.Figure, name: str) -> None:
        p = os.path.join(out_dir, f'{prefix}_{name}.png')
        fig.tight_layout(rect=[0, 0, 1, 0.95])
        fig.savefig(p, dpi=130)
        plt.close(fig)
        generated.append(p)

    # 1. Master articulation angle vs Slave articulation angle
    fig, axes = plt.subplots(3, 1, figsize=(11, 8), sharex=True)
    fig.suptitle('01 — Master Articulation Angle vs Slave Articulation Angle (Robot Joint Space, deg)', fontweight='bold')
    for i, j in enumerate((1, 2, 3)):
        axes[i].plot(t, DIRS_CAD[i] * d[f'j{j}_m_rel'], '--', color='#0275d8', lw=1.4, label=f'J{j} Master Articulation Δ (oriented)')
        axes[i].plot(t, d[f'j{j}_j_disp'], color='#2e8b57', lw=1.8, label=f'J{j} Measured Slave Articulation Δ (R={GEAR_RATIOS_CAD[i]:.0f}:1)')
        axes[i].set_ylabel(f'J{j} Joint (deg)')
        axes[i].legend(fontsize=8, loc='upper right')
        axes[i].grid(True, alpha=0.3)
    axes[-1].set_xlabel('Elapsed Time (s)')
    _save(fig, '01_master_vs_slave_articulation')

    # 2. Master displacement vs Slave displacement (XY scatter during TELEOPERATION)
    fig, axes = plt.subplots(1, 3, figsize=(13, 4.2))
    fig.suptitle('02 — Master Displacement vs Slave Articulation Displacement (Ideal 1:1 Line Shown)', fontweight='bold')
    for i, j in enumerate((1, 2, 3)):
        m = tele_mask & np.isfinite(d[f'j{j}_m_rel']) & np.isfinite(d[f'j{j}_j_disp'])
        x = DIRS_CAD[i] * d[f'j{j}_m_rel'][m]
        y = d[f'j{j}_j_disp'][m]
        axes[i].scatter(x, y, s=6, alpha=0.5, color='#2e8b57', label='Measured (TELEOP)')
        if x.size > 0:
            lim = max(5.0, float(np.nanmax(np.abs(x))))
            axes[i].plot([-lim, lim], [-lim, lim], 'k--', lw=1.0, label='Ideal 1:1 (gain=1.0)')
        axes[i].set_title(f'J{j} (R={GEAR_RATIOS_CAD[i]:.0f}:1)')
        axes[i].set_xlabel('Master Δ (deg)')
        axes[i].set_ylabel('Slave Joint Δ (deg)')
        axes[i].legend(fontsize=8)
        axes[i].grid(True, alpha=0.3)
    _save(fig, '02_master_vs_slave_displacement_xy')

    # 3. Unclamped servo target vs Clamped servo target
    fig, axes = plt.subplots(3, 1, figsize=(11, 8), sharex=True)
    fig.suptitle('03 — Unclamped Servo Shaft Target vs Clamped Servo Shaft Target', fontweight='bold')
    for i, j in enumerate((1, 2, 3)):
        axes[i].plot(t, d[f'j{j}_s_uncl'], ':', color='#d9534f', lw=1.5, label=f'J{j} Unclamped Servo Target')
        axes[i].plot(t, d[f'j{j}_s_req'], color='#0275d8', lw=1.8, label=f'J{j} Clamped Servo Target')
        axes[i].axhline(15.0, color='#888', ls='--', lw=0.8)
        axes[i].axhline(165.0, color='#888', ls='--', lw=0.8)
        axes[i].set_ylabel(f'J{j} Shaft (deg)')
        axes[i].legend(fontsize=8, loc='upper right')
        axes[i].grid(True, alpha=0.3)
    axes[-1].set_xlabel('Elapsed Time (s)')
    _save(fig, '03_unclamped_vs_clamped_servo_target')

    # 4. Requested target vs S-Curve setpoint vs Measured shaft position
    fig, axes = plt.subplots(3, 1, figsize=(11, 8), sharex=True)
    fig.suptitle('04 — Requested Servo Target vs S-Curve Setpoint vs Measured Servo Shaft', fontweight='bold')
    for i, j in enumerate((1, 2, 3)):
        axes[i].plot(t, d[f'j{j}_s_req'], ':', color='#777', lw=1.3, label=f'J{j} Requested Target')
        axes[i].plot(t, d[f'j{j}_s_sp'], 'k--', lw=1.6, label=f'J{j} S-Curve Setpoint')
        axes[i].plot(t, d[f'j{j}_s_meas'], color='#2e8b57', lw=1.8, label=f'J{j} Measured Shaft')
        axes[i].set_ylabel(f'J{j} Shaft (deg)')
        axes[i].legend(fontsize=8, loc='upper right')
        axes[i].grid(True, alpha=0.3)
    axes[-1].set_xlabel('Elapsed Time (s)')
    _save(fig, '04_target_scurve_measured_shaft')

    # 5. Master-Slave motion gain per articulation (computed over unsaturated |master_delta| >= 1.5 deg)
    gains = []
    for i, j in enumerate((1, 2, 3)):
        m = tele_mask & (d[f'j{j}_sat'] == 0) & (np.abs(d[f'j{j}_m_rel']) >= 1.5) & np.isfinite(d[f'j{j}_j_disp'])
        if np.any(m):
            x = DIRS_CAD[i] * d[f'j{j}_m_rel'][m]
            y = d[f'j{j}_j_disp'][m]
            g = float(np.dot(x, y) / max(1e-9, np.dot(x, x)))
        else:
            # Fallback to all TELEOP samples with |master_delta| >= 1.5 deg
            m2 = tele_mask & (np.abs(d[f'j{j}_m_rel']) >= 1.5) & np.isfinite(d[f'j{j}_j_disp'])
            if np.any(m2):
                x = DIRS_CAD[i] * d[f'j{j}_m_rel'][m2]
                y = d[f'j{j}_j_disp'][m2]
                g = float(np.dot(x, y) / max(1e-9, np.dot(x, x)))
            else:
                g = 0.0
        gains.append(g)
    fig, ax = plt.subplots(figsize=(8, 4.5))
    fig.suptitle('05 — Master–Slave Articulation Motion Gain (Actual Slave Joint Δ / Master Δ)', fontweight='bold')
    bars = ax.bar(['J1 (1:1)', 'J2 (4:1)', 'J3 (7:1)'], gains, color=['#0275d8', '#2e8b57', '#f0ad4e'])
    ax.axhline(1.0, color='k', ls='--', lw=1.2, label='Target 1:1 Gain (1.00)')
    ax.axhspan(0.95, 1.05, color='#2e8b57', alpha=0.15, label='Acceptance Band [0.95, 1.05]')
    for b, g in zip(bars, gains):
        ax.text(b.get_x() + b.get_width() / 2.0, g + 0.03, f'{g:.3f}', ha='center', fontweight='bold')
    ax.set_ylabel('Motion Gain (joint deg / master deg)')
    ax.legend(fontsize=8)
    ax.grid(True, axis='y', alpha=0.3)
    _save(fig, '05_motion_gain_per_joint')

    # 6. Servo shaft and articulation velocities
    fig, axes = plt.subplots(3, 1, figsize=(11, 8), sharex=True)
    fig.suptitle('06 — Measured Servo Shaft Velocity vs Robot Articulation Velocity', fontweight='bold')
    for i, j in enumerate((1, 2, 3)):
        axes[i].plot(t, d[f'j{j}_s_vel'], color='#0275d8', alpha=0.6, lw=1.2, label=f'J{j} Servo Shaft Vel (deg/s)')
        axes[i].plot(t, d[f'j{j}_j_vel'], color='#2e8b57', lw=1.8, label=f'J{j} Robot Joint Vel (deg/s, /R={GEAR_RATIOS_CAD[i]:.0f})')
        axes[i].set_ylabel(f'J{j} (deg/s)')
        axes[i].legend(fontsize=8, loc='upper right')
        axes[i].grid(True, alpha=0.3)
    axes[-1].set_xlabel('Elapsed Time (s)')
    _save(fig, '06_shaft_and_joint_velocities')

    # 7. Joint tracking error (shaft & articulation)
    fig, axes = plt.subplots(3, 1, figsize=(11, 8), sharex=True)
    fig.suptitle('07 — Tracking Error: Servo Shaft vs Robot Articulation (Setpoint - Measured)', fontweight='bold')
    for i, j in enumerate((1, 2, 3)):
        axes[i].plot(t, d[f'j{j}_s_terr'], color='#d9534f', alpha=0.55, lw=1.2, label=f'J{j} Shaft Error (deg)')
        axes[i].plot(t, d[f'j{j}_j_terr'], color='#2e8b57', lw=1.8, label=f'J{j} Articulation Error (deg)')
        axes[i].axhline(2.0, color='#888', ls=':', lw=0.9)
        axes[i].axhline(-2.0, color='#888', ls=':', lw=0.9)
        axes[i].set_ylabel(f'J{j} Err (deg)')
        axes[i].legend(fontsize=8, loc='upper right')
        axes[i].grid(True, alpha=0.3)
    axes[-1].set_xlabel('Elapsed Time (s)')
    _save(fig, '07_tracking_errors')

    # 8. Saturation events timeline
    fig, axes = plt.subplots(3, 1, figsize=(11, 6.5), sharex=True)
    fig.suptitle('08 — Saturation Events Timeline (1 = Clamped / Saturated, 0 = Unsaturated)', fontweight='bold')
    for i, j in enumerate((1, 2, 3)):
        axes[i].fill_between(t, 0, d[f'j{j}_sat'], step='post', color='#d9534f', alpha=0.55, label=f'J{j} Saturation Active')
        axes[i].set_ylim(-0.1, 1.2)
        axes[i].set_ylabel(f'J{j}')
        axes[i].legend(fontsize=8, loc='upper right')
        axes[i].grid(True, alpha=0.3)
    axes[-1].set_xlabel('Elapsed Time (s)')
    _save(fig, '08_saturation_events')

    # 9. Controller state and fault timeline
    fig, axes = plt.subplots(2, 1, figsize=(11, 6), sharex=True)
    fig.suptitle('09 — Safety State Machine & Fault Code Timeline', fontweight='bold')
    axes[0].step(t, d['state_id'], where='post', color='#0275d8', lw=1.8)
    axes[0].set_yticks([2, 3, 6, 7, 8, 9, 10, 11, 12])
    axes[0].set_yticklabels(['DISARMED', 'READ_POSE', 'WAIT_ARM', 'ARMING', 'READY', 'TELEOP', 'PAUSED', 'FAULT', 'ESTOP'], fontsize=8)
    axes[0].set_ylabel('Safety State')
    axes[0].grid(True, alpha=0.3)
    axes[1].step(t, d['fault_int'], where='post', color='#d9534f', lw=1.6, label='Fault Mask (int)')
    axes[1].set_ylabel('Fault Mask')
    axes[1].set_xlabel('Elapsed Time (s)')
    axes[1].legend(fontsize=8)
    axes[1].grid(True, alpha=0.3)
    _save(fig, '09_state_and_fault_timeline')

    # 10. Command reception frequency (instantaneous frame rate from wall_time_s)
    dt = np.diff(d['wall'])
    hz = np.where(dt > 1e-4, 1.0 / dt, np.nan)
    fig, ax = plt.subplots(figsize=(11, 4.2))
    fig.suptitle('10 — Telemetry / Control Loop Reception Frequency (Hz)', fontweight='bold')
    ax.plot(t[1:], np.clip(hz, 0, 120), color='#0275d8', lw=1.0, alpha=0.75, label=f'Instantaneous Hz (median={np.nanmedian(hz):.1f} Hz)')
    ax.axhline(50.0, color='k', ls='--', lw=1.2, label='Target 50 Hz')
    ax.set_xlabel('Elapsed Time (s)')
    ax.set_ylabel('Rate (Hz)')
    ax.legend(fontsize=8)
    ax.grid(True, alpha=0.3)
    _save(fig, '10_command_reception_frequency')

    # 11. Communication latency / command age
    fig, ax = plt.subplots(figsize=(11, 4.2))
    fig.suptitle('11 — Master Command Age / Inter-Frame Latency (ms)', fontweight='bold')
    if not np.all(np.isnan(d['cmd_age_ms'])):
        ax.plot(t, d['cmd_age_ms'], color='#2e8b57', lw=1.2, label='Master Command Age (ms)')
    else:
        ax.plot(t[1:], dt * 1000.0, color='#f0ad4e', lw=1.2, label='Inter-Frame Interval dt (ms)')
    ax.axhline(20.0, color='k', ls='--', lw=1.0, label='Nominal 20 ms (50 Hz)')
    ax.set_xlabel('Elapsed Time (s)')
    ax.set_ylabel('Latency / Age (ms)')
    ax.legend(fontsize=8)
    ax.grid(True, alpha=0.3)
    _save(fig, '11_communication_latency')

    # 12. Before-and-after Master-Slave tracking comparison
    fig, axes = plt.subplots(3, 1, figsize=(11, 8), sharex=False)
    if before_csv and os.path.exists(before_csv):
        _, db = _load_session(before_csv)
        fig.suptitle('12 — Before vs After Master–Slave Articulation Tracking Comparison', fontweight='bold')
        for i, j in enumerate((1, 2, 3)):
            axes[i].plot(db['t'], db[f'j{j}_j_disp'], color='#d9534f', alpha=0.65, lw=1.3, label=f'BEFORE J{j} Slave Joint Δ')
            axes[i].plot(t, d[f'j{j}_j_disp'], color='#2e8b57', lw=1.8, label=f'AFTER J{j} Slave Joint Δ')
            axes[i].plot(t, DIRS_CAD[i] * d[f'j{j}_m_rel'], '--', color='#0275d8', lw=1.1, label=f'AFTER J{j} Master Δ')
            axes[i].set_ylabel(f'J{j} Joint Δ (deg)')
            axes[i].legend(fontsize=8, loc='upper right')
            axes[i].grid(True, alpha=0.3)
    else:
        fig.suptitle('12 — Baseline Master–Slave Articulation Tracking Summary (Before Fix)', fontweight='bold')
        for i, j in enumerate((1, 2, 3)):
            axes[i].plot(t, DIRS_CAD[i] * d[f'j{j}_m_rel'], '--', color='#0275d8', lw=1.2, label=f'J{j} Master Δ (deg)')
            axes[i].plot(t, d[f'j{j}_j_disp'], color='#d9534f', lw=1.8, label=f'J{j} Actual Slave Joint Δ (deg, R={GEAR_RATIOS_CAD[i]:.0f}:1)')
            axes[i].set_ylabel(f'J{j} Joint Δ (deg)')
            axes[i].legend(fontsize=8, loc='upper right')
            axes[i].grid(True, alpha=0.3)
    axes[-1].set_xlabel('Elapsed Time (s)')
    _save(fig, '12_before_vs_after_comparison')

    return generated


def main() -> None:
    parser = argparse.ArgumentParser(description='Generate all 12 Master-Slave mapping diagnostic plots (Section 17).')
    parser.add_argument('csv_file', help='Primary 3-DOF telemetry CSV path')
    parser.add_argument('--before-csv', default=None, help='Optional baseline CSV for Plot 12 before/after')
    parser.add_argument('--out-dir', default='/home/team/surgisuture_ws/reports/mapping_analysis')
    parser.add_argument('--prefix', default='teleop_3dof')
    args = parser.parse_args()

    paths = generate_12_plots(args.csv_file, args.out_dir, args.prefix, before_csv=args.before_csv)
    print(f'Generated {len(paths)} plots in {args.out_dir}')


if __name__ == '__main__':
    main()
