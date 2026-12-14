#!/usr/bin/env python3
"""SURGISUTURE AI - Single-servo PWM sweep characterization (Slave ESP32, CAL_PWM mode).

Intended ONLY for a servo that is mechanically DECOUPLED from its joint (or otherwise
free to travel its full range). Drives ONE PCA9685 channel; all others stay FULL-OFF.

Sequence:
  1. Read passive feedback voltage (PWM off).
  2. Slow ramp from the estimated current position to 500 us.
  3. Step 500 -> 2500 us in fixed angular increments (default 5 deg = 55.6 us).
     At each step: hold energized (dwell), then PWM OFF briefly to read a clean voltage.
  4. Slow ramp back to the starting PWM, then DISARM.
  5. Save CSV + linear fit (V vs PWM) + plot.

Firmware enforces: 250 ms watchdog, feedback-validity abort, E-stop/fault rejection.
"""

from __future__ import annotations

import argparse
import csv
import math
import os
import statistics
import sys
import threading
import time
from datetime import datetime
from typing import List, Optional, Tuple

import serial

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src', 'surgisuture_teleop'))
from surgisuture_teleop.motion_pipeline import SCurveTrajectoryGenerator  # noqa: E402
from surgisuture_teleop.serial_protocol import (  # noqa: E402
    decode_fault_bits, decode_frame, encode_frame, parse_slave_feedback,
)


class SlaveLink:
    def __init__(self, port: str) -> None:
        self.ser = serial.Serial(port, 115200, timeout=0.02, write_timeout=0.2)
        self.lock = threading.Lock()
        self.samples: List[Tuple[float, object]] = []
        self.faults: List[str] = []
        self.stop = threading.Event()
        self.seq = 100
        self.thread = threading.Thread(target=self._reader, daemon=True)
        time.sleep(0.8)
        self.ser.reset_input_buffer()
        self.thread.start()

    def _reader(self) -> None:
        buf = b''
        while not self.stop.is_set():
            try:
                chunk = self.ser.read(self.ser.in_waiting or 1)
            except Exception:
                break
            if not chunk:
                continue
            buf += chunk
            while b'\n' in buf:
                line, buf = buf.split(b'\n', 1)
                p, _ = decode_frame(line.decode('ascii', errors='ignore').strip())
                if not p:
                    continue
                if p.startswith('SLAVE_FEEDBACK,'):
                    fb = parse_slave_feedback(p)
                    if fb:
                        with self.lock:
                            self.samples.append((time.monotonic(), fb))
                            if len(self.samples) > 20000:
                                del self.samples[:10000]
                elif p.startswith('FAULT,'):
                    with self.lock:
                        self.faults.append(p)

    def send(self, payload: str) -> None:
        self.seq += 1
        body = payload.replace('{seq}', str(self.seq))
        self.ser.write(encode_frame(body).encode('ascii'))

    def latest(self):
        with self.lock:
            return self.samples[-1][1] if self.samples else None

    def mv_since(self, t_start: float, joint: int) -> List[int]:
        with self.lock:
            return [fb.mv[joint] for (t, fb) in self.samples if t >= t_start]

    def close(self) -> None:
        try:
            self.send('DISARM_REQUEST,{seq}')
            self.ser.flush()
            time.sleep(0.15)
        finally:
            self.stop.set()
            self.thread.join(timeout=1.0)
            self.ser.close()


class SweepAbort(RuntimeError):
    pass


def hold_pwm(link: SlaveLink, joint: int, pwm: int, seconds: float) -> None:
    """Refresh CAL_PWM every 50 ms (keeps 250 ms watchdog alive) and watch for faults."""
    end = time.monotonic() + seconds
    while True:
        link.send(f'CAL_PWM,{{seq}},{joint},{pwm},1')
        fb = link.latest()
        if link.faults:
            raise SweepAbort(f'Firmware fault: {link.faults[-1]}')
        if fb is not None and fb.state_id.name in ('FAULT', 'ESTOP'):
            raise SweepAbort(f'Slave entered {fb.state_id.name}: {decode_fault_bits(fb.fault_mask)}')
        if time.monotonic() >= end:
            return
        time.sleep(0.05)


def ramp_pwm(link: SlaveLink, joint: int, start: int, stop: int, rate_us_s: float) -> None:
    """Smooth 3rd-order jerk-limited S-curve PWM ramp (zero start/stop shock)."""
    if start == stop:
        hold_pwm(link, joint, stop, 0.3)
        return
    dt = 0.05
    max_acc = max(10.0, rate_us_s * 1.5)
    max_jerk = max(20.0, max_acc * 2.0)
    gen = SCurveTrajectoryGenerator(max_vel=rate_us_s, max_acc=max_acc, max_jerk=max_jerk)
    gen.reset(float(start))
    max_steps = int(abs(stop - start) / max(1.0, rate_us_s * dt)) + 80
    for _ in range(max_steps):
        pos, vel, acc = gen.step(float(stop), dt, lo=500.0, hi=2500.0)
        hold_pwm(link, joint, int(round(pos)), 0.0)
        if abs(pos - stop) < 0.5 and abs(vel) < 1.0:
            break
        time.sleep(dt)
    hold_pwm(link, joint, stop, 0.3)


def robust_median(mv: List[int]) -> Tuple[float, float, int]:
    if not mv:
        return math.nan, math.nan, 0
    med = statistics.median(mv)
    # reject H-bridge spikes: keep samples within 60 mV of the median
    kept = [m for m in mv if abs(m - med) <= 60]
    if len(kept) < 3:
        kept = mv
    sd = statistics.pstdev(kept) if len(kept) > 1 else 0.0
    return statistics.median(kept) / 1000.0, sd / 1000.0, len(kept)


def linear_fit(xs: List[float], ys: List[float]) -> Tuple[float, float, float]:
    n = len(xs)
    mx, my = sum(xs) / n, sum(ys) / n
    sxx = sum((x - mx) ** 2 for x in xs)
    sxy = sum((x - mx) * (y - my) for x, y in zip(xs, ys))
    slope = sxy / sxx
    icpt = my - slope * mx
    ss_res = sum((y - (icpt + slope * x)) ** 2 for x, y in zip(xs, ys))
    ss_tot = sum((y - my) ** 2 for y in ys)
    r2 = 1.0 - ss_res / ss_tot if ss_tot > 0 else 0.0
    return slope, icpt, r2


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--port', default='/dev/ttyUSB1')
    ap.add_argument('--joint', type=int, default=0, help='0=J1, 1=J2, 2=J3')
    ap.add_argument('--pwm-min', type=int, default=500)
    ap.add_argument('--pwm-max', type=int, default=2500)
    ap.add_argument('--step-deg', type=float, default=5.0)
    ap.add_argument('--dwell', type=float, default=1.0, help='energized hold per step (s)')
    ap.add_argument('--off-read', type=float, default=0.4, help='PWM-off clean read per step (s)')
    ap.add_argument('--ramp-deg-s', type=float, default=5.0, help='approach/return speed')
    ap.add_argument('--start-pwm', type=int, default=0, help='0 = estimate from current voltage')
    ap.add_argument('--out-dir', default='/home/team/surgisuture_ws/reports/commissioning_logs')
    args = ap.parse_args()

    j = args.joint
    us_per_deg = (args.pwm_max - args.pwm_min) / 180.0
    step_us = args.step_deg * us_per_deg
    ramp_us_s = args.ramp_deg_s * us_per_deg
    n_steps = int(round(180.0 / args.step_deg))
    pwm_points = [int(round(args.pwm_min + k * step_us)) for k in range(n_steps + 1)]

    os.makedirs(args.out_dir, exist_ok=True)
    stamp = datetime.now().strftime('%Y%m%d_%H%M%S')
    csv_path = os.path.join(args.out_dir, f'servo_sweep_J{j + 1}_{stamp}.csv')

    link = SlaveLink(args.port)
    rows = []
    start_pwm = args.start_pwm
    try:
        link.send('FAULT_CLEAR,{seq}')
        time.sleep(0.4)
        link.faults.clear()
        t0 = time.monotonic()
        time.sleep(0.5)
        v0, sd0, _ = robust_median(link.mv_since(t0, j))
        if not math.isfinite(v0):
            raise SweepAbort('No feedback received from Slave')
        if start_pwm == 0:
            # rough estimate from previous J1 measurements; only used to start the approach ramp
            start_pwm = int(round(500 + (2.4679 - v0) / 1.1304 * 2000))
            start_pwm = max(args.pwm_min, min(args.pwm_max, start_pwm))
        print(f'J{j + 1} passive voltage = {v0:.4f} V (sd {sd0 * 1000:.1f} mV) -> start PWM {start_pwm} us')
        print(f'Sweep plan: {len(pwm_points)} points, {args.pwm_min}->{args.pwm_max} us, '
              f'step {args.step_deg:.1f} deg = {step_us:.1f} us, ramp {args.ramp_deg_s:.1f} deg/s')

        print(f'Approach ramp {start_pwm} -> {args.pwm_min} us ...')
        hold_pwm(link, j, start_pwm, 0.4)
        ramp_pwm(link, j, start_pwm, args.pwm_min, ramp_us_s)

        for k, pwm in enumerate(pwm_points):
            cmd_deg = (pwm - args.pwm_min) / us_per_deg
            hold_pwm(link, j, pwm, args.dwell * 0.5)
            t_h = time.monotonic()
            hold_pwm(link, j, pwm, args.dwell * 0.5)
            v_hold, sd_hold, n_hold = robust_median(link.mv_since(t_h, j))
            hold_pwm(link, j, 0, 0.12)            # PWM off: let H-bridge noise disappear
            t_o = time.monotonic()
            hold_pwm(link, j, 0, args.off_read)
            v_off, sd_off, n_off = robust_median(link.mv_since(t_o, j))
            rows.append([pwm, round(cmd_deg, 2), round(v_hold, 4), round(sd_hold * 1000, 2), n_hold,
                         round(v_off, 4), round(sd_off * 1000, 2), n_off])
            dv = (v_off - rows[-2][5]) * 1000 if k > 0 else 0.0
            print(f'  [{k + 1:2d}/{len(pwm_points)}] PWM {pwm:4d} us ({cmd_deg:5.1f} deg) | '
                  f'V_hold {v_hold:.4f} V | V_off {v_off:.4f} V (sd {sd_off * 1000:4.1f} mV) | dV {dv:+6.1f} mV')

        print(f'Return ramp {pwm_points[-1]} -> {start_pwm} us ...')
        hold_pwm(link, j, pwm_points[-1], 0.3)
        ramp_pwm(link, j, pwm_points[-1], start_pwm, ramp_us_s)
        hold_pwm(link, j, start_pwm, 0.5)
    except SweepAbort as exc:
        print(f'\n*** SWEEP ABORTED: {exc}')
    except KeyboardInterrupt:
        print('\n*** Operator interrupt')
    finally:
        link.close()
        fb = link.latest()
        if fb is not None:
            print(f'Post-disarm: state={fb.state_id.name} pwm_us={fb.pwm_us}')

    with open(csv_path, 'w', newline='', encoding='utf-8') as f:
        w = csv.writer(f)
        w.writerow(['pwm_us', 'cmd_deg', 'v_hold_v', 'v_hold_sd_mv', 'n_hold',
                    'v_off_v', 'v_off_sd_mv', 'n_off'])
        w.writerows(rows)
    print(f'\nCSV saved: {csv_path} ({len(rows)} points)')

    good = [r for r in rows if math.isfinite(r[5])]
    if len(good) >= 5:
        # fit on interior 10..90 % to avoid end-stop saturation
        lo_i, hi_i = int(len(good) * 0.1), int(math.ceil(len(good) * 0.9))
        core = good[lo_i:hi_i] if hi_i - lo_i >= 5 else good
        slope, icpt, r2 = linear_fit([r[0] for r in core], [r[5] for r in core])
        v500, v2500 = icpt + slope * 500.0, icpt + slope * 2500.0
        resid = [r[5] - (icpt + slope * r[0]) for r in good]
        print('\n=== LINEAR FIT (V_off vs PWM, interior points) ===')
        print(f'  slope      = {slope * 1000:.4f} mV/us  ({slope * us_per_deg * 1000:.2f} mV/deg)')
        print(f'  R^2        = {r2:.5f}')
        print(f'  V @ 500 us  (vAt0Deg)   = {v500:.4f} V')
        print(f'  V @ 2500 us (vAt180Deg) = {v2500:.4f} V')
        print(f'  max |residual| = {max(abs(x) for x in resid) * 1000:.1f} mV')
        try:
            import matplotlib
            matplotlib.use('Agg')
            import matplotlib.pyplot as plt
            fig, ax = plt.subplots(2, 1, figsize=(10, 7), sharex=True)
            ax[0].plot([r[0] for r in good], [r[5] for r in good], 'o-', label='V (PWM off)')
            ax[0].plot([r[0] for r in good], [r[2] for r in good], 'x', alpha=0.6, label='V (holding)')
            ax[0].plot([500, 2500], [v500, v2500], '--', label=f'fit R2={r2:.4f}')
            ax[0].set_ylabel('Feedback (V)')
            ax[0].legend()
            ax[0].grid(alpha=0.3)
            ax[0].set_title(f'J{j + 1} MG996R PWM sweep characterization')
            ax[1].bar([r[0] for r in good], [x * 1000 for x in resid], width=step_us * 0.6)
            ax[1].set_ylabel('Residual (mV)')
            ax[1].set_xlabel('PWM (us)')
            ax[1].grid(alpha=0.3)
            fig.tight_layout()
            png = csv_path.replace('.csv', '.png')
            fig.savefig(png, dpi=140)
            print(f'Plot saved: {png}')
        except Exception as exc:  # plotting is optional
            print(f'(plot skipped: {exc})')
    return 0


if __name__ == '__main__':
    sys.exit(main())
