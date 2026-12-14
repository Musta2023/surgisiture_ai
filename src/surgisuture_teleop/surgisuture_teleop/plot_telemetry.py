#!/usr/bin/env python3
"""Generate Joint Tracking, Velocity, Feedback Voltage & Comm Status Plots from Real CSV Logs.

Reads a CSV file produced by `physical_telemetry_logger` (NEVER fabricates data) and outputs:
  1. <prefix>_positions_and_master.png  : Master delta, Requested target, Ramped setpoint, Actual position (J1-J3)
  2. <prefix>_errors_and_velocity.png   : Tracking error vs Total following error & Measured velocity (J1-J3)
  3. <prefix>_voltage_pwm_comm.png      : Analog feedback voltages (V), PWM (us), and Comm/Safety status
"""

from __future__ import annotations

import argparse
import csv
import math
import os
from typing import Dict, List

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt


def _to_float(val: str) -> float:
    if val is None or val.strip() == '':
        return math.nan
    try:
        return float(val)
    except ValueError:
        return math.nan


def load_telemetry_csv(csv_path: str) -> Dict[str, List[float]]:
    cols: Dict[str, List[float]] = {}
    with open(csv_path, 'r', encoding='utf-8') as f:
        reader = csv.DictReader(f)
        if not reader.fieldnames:
            raise ValueError(f'Empty CSV file: {csv_path}')
        for name in reader.fieldnames:
            cols[name] = []
        for row in reader:
            for name in reader.fieldnames:
                if name in ('safety_state', 'command_source', 'fault_mask'):
                    cols[name].append(1.0 if row.get(name, '') not in ('', '0x0000', 'FAULT', 'ESTOP') else 0.0)
                else:
                    cols[name].append(_to_float(row.get(name, '')))
    return cols


def generate_commissioning_plots(csv_path: str, output_dir: str) -> List[str]:
    data = load_telemetry_csv(csv_path)
    t = data.get('elapsed_s', [])
    if len(t) < 2:
        raise ValueError(f'Need at least 2 rows in {csv_path} to plot (found {len(t)})')

    os.makedirs(output_dir, exist_ok=True)
    stem = os.path.splitext(os.path.basename(csv_path))[0]
    outputs: List[str] = []

    # 1. Positions & Master Displacement (J1, J2, J3)
    fig, axes = plt.subplots(3, 1, figsize=(12, 9), sharex=True)
    for j in (1, 2, 3):
        ax = axes[j - 1]
        ax.plot(t, data[f'j{j}_requested_deg'], label='Requested Target (deg)', linestyle='--', alpha=0.8)
        ax.plot(t, data[f'j{j}_ramped_setpoint_deg'], label='Ramped Setpoint (deg)', linewidth=1.8)
        ax.plot(t, data[f'j{j}_measured_deg'], label='Actual Measured (deg)', linewidth=1.5)
        ax.set_ylabel(f'J{j} Angle (deg)')
        ax.grid(True, alpha=0.3)
        ax_m = ax.twinx()
        ax_m.plot(t, data[f'j{j}_master_rel_deg'], label='Master Delta (deg)', color='gray', linestyle=':', alpha=0.7)
        ax_m.set_ylabel('Master Δ (deg)', color='gray')
        if j == 1:
            ax.set_title('SURGISUTURE AI 3-DOF Physical Commissioning — Setpoint vs Measured Position')
            ax.legend(loc='upper left', fontsize=8)
            ax_m.legend(loc='upper right', fontsize=8)
    axes[-1].set_xlabel('Elapsed Time (s)')
    fig.tight_layout()
    p1 = os.path.join(output_dir, f'{stem}_positions_and_master.png')
    fig.savefig(p1, dpi=150)
    plt.close(fig)
    outputs.append(p1)

    # 2. Tracking Error (separate from Total Following Error) & Measured Velocity
    fig, axes = plt.subplots(3, 2, figsize=(13, 9), sharex=True)
    for j in (1, 2, 3):
        ax_e = axes[j - 1][0]
        ax_e.plot(t, data[f'j{j}_tracking_err_deg'], label='Tracking Error (ramped - meas)', linewidth=1.5)
        ax_e.plot(t, data[f'j{j}_total_follow_err_deg'], label='Total Following Error (req - meas)', linestyle='--', alpha=0.8)
        ax_e.axhline(0.0, color='black', linewidth=0.7)
        ax_e.set_ylabel(f'J{j} Error (deg)')
        ax_e.grid(True, alpha=0.3)
        if j == 1:
            ax_e.set_title('Tracking Error vs Total Following Error')
            ax_e.legend(fontsize=8)

        ax_v = axes[j - 1][1]
        ax_v.plot(t, data[f'j{j}_vel_deg_s'], color='tab:orange', label='Measured Velocity (deg/s)')
        ax_v.axhline(0.0, color='black', linewidth=0.7)
        ax_v.set_ylabel(f'J{j} Vel (deg/s)')
        ax_v.grid(True, alpha=0.3)
        if j == 1:
            ax_v.set_title('Estimated Physical Velocity (from Analog Feedback)')
            ax_v.legend(fontsize=8)
    axes[-1][0].set_xlabel('Elapsed Time (s)')
    axes[-1][1].set_xlabel('Elapsed Time (s)')
    fig.tight_layout()
    p2 = os.path.join(output_dir, f'{stem}_errors_and_velocity.png')
    fig.savefig(p2, dpi=150)
    plt.close(fig)
    outputs.append(p2)

    # 3. Analog Feedback Voltages, PWM & Communication Status
    fig, axes = plt.subplots(3, 1, figsize=(12, 8), sharex=True)
    for j in (1, 2, 3):
        axes[0].plot(t, data[f'j{j}_feedback_v'], label=f'J{j} Feedback (V)')
        axes[1].plot(t, data[f'j{j}_pwm_us'], label=f'J{j} PWM (us)')
    axes[0].set_ylabel('Feedback Voltage (V)')
    axes[0].set_title('Analog Feedback Voltages, Applied PWM, and Link Health')
    axes[0].legend(loc='upper right', fontsize=8)
    axes[0].grid(True, alpha=0.3)

    axes[1].set_ylabel('PWM Pulse (us)')
    axes[1].legend(loc='upper right', fontsize=8)
    axes[1].grid(True, alpha=0.3)

    axes[2].step(t, data['master_connected'], where='post', label='Master Link OK')
    axes[2].step(t, data['slave_valid_fb'], where='post', linestyle='--', label='Slave Analog FB Valid')
    axes[2].set_ylabel('Link / FB Status')
    axes[2].set_ylim(-0.1, 1.2)
    axes[2].set_xlabel('Elapsed Time (s)')
    axes[2].legend(loc='upper right', fontsize=8)
    axes[2].grid(True, alpha=0.3)

    fig.tight_layout()
    p3 = os.path.join(output_dir, f'{stem}_voltage_pwm_comm.png')
    fig.savefig(p3, dpi=150)
    plt.close(fig)
    outputs.append(p3)

    return outputs


def main() -> None:
    parser = argparse.ArgumentParser(description='Plot SURGISUTURE AI 3-DOF commissioning CSV telemetry.')
    parser.add_argument('csv_file', help='Path to recorded commissioning CSV file')
    parser.add_argument('--output-dir', default='', help='Output directory for PNG plots (defaults to CSV folder)')
    args = parser.parse_args()

    out_dir = args.output_dir if args.output_dir else os.path.dirname(os.path.abspath(args.csv_file))
    paths = generate_commissioning_plots(args.csv_file, out_dir)
    for p in paths:
        print(f'Generated plot: {p}')


if __name__ == '__main__':
    main()
