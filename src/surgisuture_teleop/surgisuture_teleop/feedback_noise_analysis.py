#!/usr/bin/env python3
"""Offline Replay, Quantitative Filter Comparison, and 8-Plot Generator (Section 6 & 7).

Replays real J1 experimental CSV datasets through all required filter pipelines:
  - Raw ADC without filtering
  - Median filter (N=3, 5, 7, 9)
  - Median + EMA
  - Median + Hampel (N=7, 3*MAD)
  - Median + Hampel + Adaptive EMA (alpha_stat=0.15, alpha_mov=0.60)

Generates all 8 required experimental plots without fabricating any data.
"""

from __future__ import annotations

import argparse
import csv
import math
import os
import statistics
from typing import Dict, List, Optional, Tuple

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

from surgisuture_teleop.feedback_filter import (
    AnalogFeedbackFilter,
    AnomalyFlags,
    FeedbackFilterConfig,
    FilterSampleOutput,
    build_named_pipelines,
    estimate_filter_latency_ms,
)


def replay_csv(
    csv_path: str,
    cfg: FeedbackFilterConfig,
) -> Tuple[List[Dict[str, float]], List[FilterSampleOutput]]:
    raw_rows: List[Dict[str, float]] = []
    with open(csv_path, 'r', encoding='utf-8') as f:
        for r in csv.DictReader(f):
            row: Dict[str, float] = {}
            for k, v in r.items():
                if k in ('state', 'fault_hex', 'safety_state', 'command_source'):
                    continue
                try:
                    row[k] = float(v)
                except (ValueError, TypeError):
                    row[k] = math.nan
            raw_rows.append(row)

    flt = AnalogFeedbackFilter(cfg)
    outs: List[FilterSampleOutput] = []
    for r in raw_rows:
        t = r.get('elapsed_s', 0.0)
        v = r.get('v_j1', r.get('raw_v', math.nan))
        adc = int(r['raw_adc']) if 'raw_adc' in r and math.isfinite(r['raw_adc']) else -1
        outs.append(flt.update(v, t, raw_adc=adc))
    return raw_rows, outs


def compute_metrics(
    raw_rows: List[Dict[str, float]],
    outs: List[FilterSampleOutput],
    cfg: FeedbackFilterConfig,
) -> Dict[str, float]:
    errs: List[float] = []
    settled_errs: List[float] = []
    settled_vs: List[float] = []
    settled_as: List[float] = []
    proc_us: List[float] = []
    outliers = 0
    faults = 0

    for r, o in zip(raw_rows, outs):
        proc_us.append(o.proc_time_us)
        if o.outlier_flags != AnomalyFlags.NONE:
            outliers += 1
        if o.persistent_fault:
            faults += 1
        setp = r.get('setpoint_deg', math.nan)
        t = r.get('elapsed_s', 0.0)
        if math.isfinite(setp) and math.isfinite(o.filtered_angle_deg):
            e = setp - o.filtered_angle_deg
            errs.append(e)
            # Settled phase-1 window (5.2..6.0 s) where setpoint == 113.49 deg
            if 5.2 <= t <= 6.0:
                settled_errs.append(e)
                settled_vs.append(o.filtered_v)
                settled_as.append(o.filtered_angle_deg)

    # Spike count (> 15 deg instantaneous jump in filtered angle)
    big_jumps = 0
    prev_a: Optional[float] = None
    for o in outs:
        if math.isfinite(o.filtered_angle_deg):
            if prev_a is not None and abs(o.filtered_angle_deg - prev_a) > 15.0:
                big_jumps += 1
            prev_a = o.filtered_angle_deg

    rms_err = math.sqrt(sum(e * e for e in errs) / len(errs)) if errs else math.nan
    max_err = max(abs(e) for e in errs) if errs else math.nan
    stat_v_rms_mv = statistics.pstdev(settled_vs) * 1000.0 if len(settled_vs) > 1 else math.nan
    stat_a_rms_deg = statistics.pstdev(settled_as) if len(settled_as) > 1 else math.nan
    settled_mean_err = statistics.mean(settled_errs) if settled_errs else math.nan

    return {
        'rms_track_err_deg': rms_err,
        'max_track_err_deg': max_err,
        'settled_mean_err_deg': settled_mean_err,
        'settled_v_rms_mv': stat_v_rms_mv,
        'settled_a_rms_deg': stat_a_rms_deg,
        'big_jumps_gt15deg': float(big_jumps),
        'outliers_flagged': float(outliers),
        'persistent_faults': float(faults),
        'mean_proc_us': statistics.mean(proc_us) if proc_us else 0.0,
        'est_latency_ms': estimate_filter_latency_ms(cfg),
    }


def generate_8_diagnostic_plots(
    raw_rows: List[Dict[str, float]],
    selected_outs: List[FilterSampleOutput],
    selected_name: str,
    comparison: Dict[str, Dict[str, float]],
    out_dir: str,
    prefix: str,
    stationary_csv: Optional[str] = None,
) -> List[str]:
    os.makedirs(out_dir, exist_ok=True)
    paths: List[str] = []
    t = [r.get('elapsed_s', 0.0) for r in raw_rows]
    raw_v = [o.raw_v for o in selected_outs]
    filt_v = [o.filtered_v for o in selected_outs]
    raw_a = [o.raw_angle_deg for o in selected_outs]
    filt_a = [o.filtered_angle_deg for o in selected_outs]
    tgt = [r.get('target_deg', math.nan) for r in raw_rows]
    setp = [r.get('setpoint_deg', math.nan) for r in raw_rows]

    raw_err = [s - a if (math.isfinite(s) and math.isfinite(a)) else math.nan for s, a in zip(setp, raw_a)]
    filt_err = [s - a if (math.isfinite(s) and math.isfinite(a)) else math.nan for s, a in zip(setp, filt_a)]
    out_t = [ti for ti, o in zip(t, selected_outs) if o.outlier_flags != AnomalyFlags.NONE]
    out_v = [o.raw_v for o in selected_outs if o.outlier_flags != AnomalyFlags.NONE]

    # Plot 1: Raw voltage vs filtered voltage
    fig, ax = plt.subplots(figsize=(11, 4.5))
    ax.plot(t, raw_v, alpha=0.45, color='tab:red', label='Raw Feedback Voltage (V)')
    ax.plot(t, filt_v, linewidth=1.8, color='tab:blue', label=f'Filtered Voltage ({selected_name})')
    ax.set_title('1. J1 Raw Voltage vs Software-Filtered Voltage')
    ax.set_xlabel('Time (s)'); ax.set_ylabel('Voltage (V)'); ax.legend(); ax.grid(alpha=0.3)
    p = os.path.join(out_dir, f'{prefix}_01_raw_vs_filtered_voltage.png')
    fig.tight_layout(); fig.savefig(p, dpi=140); plt.close(fig); paths.append(p)

    # Plot 2: Raw angle vs filtered angle
    fig, ax = plt.subplots(figsize=(11, 4.5))
    ax.plot(t, raw_a, alpha=0.45, color='tab:red', label='Raw Unfiltered Angle (deg)')
    ax.plot(t, filt_a, linewidth=1.8, color='tab:blue', label=f'Filtered Angle ({selected_name})')
    ax.set_title('2. J1 Raw Angle vs Software-Filtered Angle')
    ax.set_xlabel('Time (s)'); ax.set_ylabel('Angle (deg)'); ax.legend(); ax.grid(alpha=0.3)
    p = os.path.join(out_dir, f'{prefix}_02_raw_vs_filtered_angle.png')
    fig.tight_layout(); fig.savefig(p, dpi=140); plt.close(fig); paths.append(p)

    # Plot 3: Target vs S-Curve setpoint vs filtered feedback
    fig, ax = plt.subplots(figsize=(11, 4.5))
    ax.plot(t, tgt, '--', color='gray', label='Requested Target (deg)')
    ax.plot(t, setp, linewidth=2.0, color='tab:green', label='3rd-Order S-Curve Setpoint (deg)')
    ax.plot(t, filt_a, linewidth=1.6, color='tab:blue', label=f'Filtered Feedback ({selected_name})')
    ax.set_title('3. Target vs S-Curve Setpoint vs Software-Filtered J1 Feedback')
    ax.set_xlabel('Time (s)'); ax.set_ylabel('Angle (deg)'); ax.legend(); ax.grid(alpha=0.3)
    p = os.path.join(out_dir, f'{prefix}_03_target_scurve_filtered.png')
    fig.tight_layout(); fig.savefig(p, dpi=140); plt.close(fig); paths.append(p)

    # Plot 4: Tracking error before and after filtering
    fig, ax = plt.subplots(figsize=(11, 4.5))
    ax.plot(t, raw_err, alpha=0.45, color='tab:red', label='Raw Tracking Error (deg)')
    ax.plot(t, filt_err, linewidth=1.7, color='tab:blue', label=f'Filtered Tracking Error ({selected_name})')
    ax.axhline(0.0, color='k', lw=0.7)
    ax.axhline(2.0, color='g', ls=':', lw=0.9, label='±2° Settled Target Band')
    ax.axhline(-2.0, color='g', ls=':', lw=0.9)
    ax.set_title('4. J1 Tracking Error Before and After Software Filtering')
    ax.set_xlabel('Time (s)'); ax.set_ylabel('Tracking Error (deg)'); ax.legend(); ax.grid(alpha=0.3)
    p = os.path.join(out_dir, f'{prefix}_04_tracking_error_before_after.png')
    fig.tight_layout(); fig.savefig(p, dpi=140); plt.close(fig); paths.append(p)

    # Plot 5: Detected outliers
    fig, ax = plt.subplots(figsize=(11, 4.5))
    ax.plot(t, raw_v, alpha=0.4, color='gray', label='Raw Voltage (V)')
    ax.plot(t, filt_v, linewidth=1.6, color='tab:blue', label='Filtered Voltage (V)')
    ax.scatter(out_t, out_v, s=16, color='tab:red', zorder=5, label=f'Detected Outliers (n={len(out_t)})')
    ax.set_title('5. Detected Impulsive Voltage Outliers (Hampel + Plausibility Flags)')
    ax.set_xlabel('Time (s)'); ax.set_ylabel('Voltage (V)'); ax.legend(); ax.grid(alpha=0.3)
    p = os.path.join(out_dir, f'{prefix}_05_detected_outliers.png')
    fig.tight_layout(); fig.savefig(p, dpi=140); plt.close(fig); paths.append(p)

    # Plot 6: Stationary noise distribution
    stat_raw_mv: List[float] = []
    stat_flt_mv: List[float] = []
    if stationary_csv and os.path.exists(stationary_csv):
        with open(stationary_csv, 'r', encoding='utf-8') as f:
            srows = list(csv.DictReader(f))
        rvs = [float(r['raw_v']) for r in srows if 'raw_v' in r]
        fvs = [float(r['filtered_v']) for r in srows if 'filtered_v' in r]
        if rvs and fvs:
            mr, mf = statistics.mean(rvs), statistics.mean(fvs)
            stat_raw_mv = [(x - mr) * 1000.0 for x in rvs]
            stat_flt_mv = [(x - mf) * 1000.0 for x in fvs]
    if not stat_raw_mv:
        # Fallback to settled window in replay
        rv_w = [o.raw_v for r, o in zip(raw_rows, selected_outs) if 5.2 <= r.get('elapsed_s', 0.0) <= 6.0]
        fv_w = [o.filtered_v for r, o in zip(raw_rows, selected_outs) if 5.2 <= r.get('elapsed_s', 0.0) <= 6.0 and math.isfinite(o.filtered_v)]
        if rv_w and fv_w:
            mr, mf = statistics.mean(rv_w), statistics.mean(fv_w)
            stat_raw_mv = [(x - mr) * 1000.0 for x in rv_w]
            stat_flt_mv = [(x - mf) * 1000.0 for x in fv_w]

    fig, ax = plt.subplots(figsize=(10, 4.5))
    if stat_raw_mv:
        ax.hist(stat_raw_mv, bins=30, alpha=0.45, color='tab:red', label=f'Raw (std={statistics.pstdev(stat_raw_mv):.2f} mV)')
        ax.hist(stat_flt_mv, bins=30, alpha=0.70, color='tab:blue', label=f'Filtered (std={statistics.pstdev(stat_flt_mv):.2f} mV)')
    ax.set_title('6. Stationary Voltage Noise Distribution (Centered mV)')
    ax.set_xlabel('Deviation from Mean (mV)'); ax.set_ylabel('Sample Count'); ax.legend(); ax.grid(alpha=0.3)
    p = os.path.join(out_dir, f'{prefix}_06_stationary_noise_distribution.png')
    fig.tight_layout(); fig.savefig(p, dpi=140); plt.close(fig); paths.append(p)

    # Plot 7: Filter latency & RMS tracking error trade-off across methods
    names = list(comparison.keys())
    lats = [comparison[k]['est_latency_ms'] for k in names]
    rmss = [comparison[k]['rms_track_err_deg'] for k in names]
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(12, 4.5))
    ax1.barh(names, lats, color='tab:orange')
    ax1.axvline(20.0, color='r', ls='--', label='20 ms target')
    ax1.set_xlabel('Estimated Group Delay (ms)'); ax1.set_title('7a. Filter Latency Comparison'); ax1.legend(); ax1.grid(alpha=0.3)
    ax2.barh(names, rmss, color='tab:blue')
    ax2.set_xlabel('RMS Tracking Error (deg)'); ax2.set_title('7b. RMS Tracking Error by Method'); ax2.grid(alpha=0.3)
    fig.tight_layout()
    p = os.path.join(out_dir, f'{prefix}_07_filter_latency_and_comparison.png')
    fig.savefig(p, dpi=140); plt.close(fig); paths.append(p)

    # Plot 8: HOME repeatability across cycle checkpoints
    home_val = raw_rows[0].get('home_deg', setp[0]) if raw_rows else math.nan
    checkpoints_lbl = ['Start HOME', 'After +20° Return', 'Final HOME']
    cp_times = [0.2, 11.8, max(t) - 0.1] if t else [0.0, 0.0, 0.0]
    cp_raw, cp_flt = [], []
    for ct in cp_times:
        idx = min(range(len(t)), key=lambda i: abs(t[i] - ct)) if t else 0
        cp_raw.append(raw_a[idx] - home_val if math.isfinite(raw_a[idx]) else 0.0)
        cp_flt.append(filt_a[idx] - home_val if math.isfinite(filt_a[idx]) else 0.0)
    x = list(range(len(checkpoints_lbl)))
    fig, ax = plt.subplots(figsize=(9, 4.5))
    ax.bar([xi - 0.18 for xi in x], cp_raw, width=0.35, alpha=0.6, color='tab:red', label='Raw Offset from HOME (deg)')
    ax.bar([xi + 0.18 for xi in x], cp_flt, width=0.35, color='tab:blue', label='Filtered Offset from HOME (deg)')
    ax.axhline(0.0, color='k', lw=0.7)
    ax.set_xticks(x); ax.set_xticklabels(checkpoints_lbl)
    ax.set_ylabel('Error vs Captured HOME (deg)'); ax.set_title('8. J1 HOME Repeatability (Raw vs Filtered)')
    ax.legend(); ax.grid(alpha=0.3)
    p = os.path.join(out_dir, f'{prefix}_08_home_repeatability.png')
    fig.tight_layout(); fig.savefig(p, dpi=140); plt.close(fig); paths.append(p)

    return paths


def main() -> None:
    ap = argparse.ArgumentParser(description='Replay J1 raw feedback dataset across 5 software filters and generate 8 plots.')
    ap.add_argument('csv_file', help='Path to recorded J1 CSV telemetry file')
    ap.add_argument('--sample-rate-hz', type=float, default=50.0)
    ap.add_argument('--stationary-csv', default='', help='Optional dedicated 500 Hz stationary log for Plot 6')
    ap.add_argument('--out-dir', default='/home/team/surgisuture_ws/reports/noise_analysis')
    ap.add_argument('--prefix', default='j1_replay')
    args = ap.parse_args()

    pipelines = build_named_pipelines(sample_rate_hz=args.sample_rate_hz)
    comparison: Dict[str, Dict[str, float]] = {}
    all_outs: Dict[str, List[FilterSampleOutput]] = {}
    raw_rows: List[Dict[str, float]] = []

    print(f'\n=== REPLAY COMPARISON ({args.csv_file} @ {args.sample_rate_hz:.0f} Hz) ===')
    print(f'{"Method":24s} | {"RMS err":>8s} | {"Max err":>8s} | {"Stat mV":>8s} | {"Stat deg":>8s} | {"Outliers":>8s} | {"Latency":>8s} | {"Proc us":>7s}')
    print('-' * 102)
    for name, cfg in pipelines.items():
        raw_rows, outs = replay_csv(args.csv_file, cfg)
        m = compute_metrics(raw_rows, outs, cfg)
        comparison[name] = m
        all_outs[name] = outs
        print(
            f'{name:24s} | {m["rms_track_err_deg"]:7.2f}° | {m["max_track_err_deg"]:7.2f}° | '
            f'{m["settled_v_rms_mv"]:6.2f}mV | {m["settled_a_rms_deg"]:7.2f}° | '
            f'{int(m["outliers_flagged"]):8d} | {m["est_latency_ms"]:6.1f}ms | {m["mean_proc_us"]:6.1f}us'
        )

    best_name = 'median5_hampel7_aema'
    paths = generate_8_diagnostic_plots(
        raw_rows=raw_rows,
        selected_outs=all_outs[best_name],
        selected_name=best_name,
        comparison=comparison,
        out_dir=args.out_dir,
        prefix=args.prefix,
        stationary_csv=args.stationary_csv or None,
    )
    print(f'\nGenerated {len(paths)} plots in {args.out_dir}')


if __name__ == '__main__':
    main()
