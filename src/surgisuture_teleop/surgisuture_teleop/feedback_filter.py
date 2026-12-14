"""Reusable Software-Only Digital Filtering & Anomaly Detection Module for MG996R Analog Feedback.

Implements the configurable pipeline (Section 3 & 4):
  Raw ADC -> Range Validation -> Median Filter (N=3,5,7,9)
          -> Optional Hampel Filter (N=7, k=3*MAD, safe near-zero MAD)
          -> Physical Plausibility Check (rate-of-change spike flagging without hiding real motion)
          -> Adaptive EMA (alpha_stationary=0.15, alpha_moving=0.60)
          -> Individual Calibration (J1: vAt0Deg=2.7773V, vAt180Deg=0.9823V)
          -> Validated Joint Feedback

Strict Safety & Honesty Rules:
  - NEVER replaces invalid measurements with the commanded angle.
  - Preserves raw ADC, raw voltage, median voltage, filtered voltage, outlier flags, and validity.
  - Triggers persistent feedback fault if abnormal measurements persist beyond threshold.
"""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass, field
import math
import statistics
import time
from typing import Deque, Dict, List, Optional, Tuple


@dataclass
class FeedbackFilterConfig:
    """Configurable parameters for software-only MG996R analog feedback filtering."""

    sample_rate_hz: float = 500.0
    # Range validation (ESP32 12-bit 11 dB attenuation)
    adc_sat_low_counts: int = 15
    adc_sat_high_counts: int = 4080
    valid_min_v: float = 0.250
    valid_max_v: float = 3.050

    # Pipeline stage switches
    use_quiet_valley: bool = False  # Adaptive unipolar ground-bounce quiet-valley extractor
    qv_window: int = 12             # 12 samples @ 500 Hz = 24 ms (> 1 full 50 Hz PWM cycle)
    qv_bounce_spread_v: float = 0.075
    qv_valley_pair_v: float = 0.050
    qv_single_trust_v: float = 0.090

    use_median: bool = True
    median_window: int = 5          # Evaluable: 3, 5, 7, 9
    use_hampel: bool = True
    hampel_window: int = 7          # Default: 7 samples
    hampel_n_sigma: float = 3.0     # Default: 3 robust standard deviations (1.4826 * MAD)
    hampel_min_mad_v: float = 0.004 # Near-zero MAD floor (4 mV) prevents false flagging on quiet ADC
    use_plausibility: bool = True
    # Physical servo maximum unloaded speed is ~350-500 deg/s (~3.5-5 V/s);
    # bounded dt ceiling catches sustained 100%-duty stall plateaus while preserving genuine motion.
    max_plausible_dv_dt_v_s: float = 5.0
    max_single_step_jump_v: float = 0.080
    max_plausibility_dt_s: float = 0.050

    use_adaptive_ema: bool = True
    alpha_stationary: float = 0.15
    alpha_moving: float = 0.60
    # Voltage innovation threshold (V) to smoothly blend alpha_stationary -> alpha_moving
    motion_thresh_low_v: float = 0.006   # ~0.6 deg
    motion_thresh_high_v: float = 0.025  # ~2.5 deg

    # Persistent fault detection
    persistent_fault_samples: int = 125  # 250 ms @ 500 Hz

    # Individual per-servo calibration (J1 37-point validated defaults; NEVER blindly reused across servos!)
    v_at_0_deg: float = 2.7773
    v_at_180_deg: float = 0.9823
    servo_to_joint_sign: float = 1.0
    transmission_ratio: float = 1.0
    servo_zero_ref_deg: float = 90.0
    joint_zero_offset_deg: float = 0.0


class AnomalyFlags:
    NONE = 0x00
    ADC_SATURATED = 0x01
    VOLTAGE_OUT_OF_RANGE = 0x02
    HAMPEL_OUTLIER = 0x04
    PLAUSIBILITY_SPIKE = 0x08
    PERSISTENT_FAULT = 0x10
    MISSING_SAMPLE = 0x20
    GROUND_BOUNCE = 0x40


@dataclass
class FilterSampleOutput:
    timestamp_s: float
    raw_adc: int
    raw_v: float
    median_v: float
    hampel_v: float
    filtered_v: float
    raw_angle_deg: float
    filtered_angle_deg: float
    robot_joint_deg: float
    outlier_flags: int
    valid: bool
    persistent_fault: bool
    alpha_used: float
    proc_time_us: float


class AnalogFeedbackFilter:
    """Stateful single-joint software-only digital filter for MG996R potentiometer feedback."""

    def __init__(self, config: Optional[FeedbackFilterConfig] = None) -> None:
        self.cfg = config or FeedbackFilterConfig()
        self._qv_buf: Deque[float] = deque(maxlen=max(4, self.cfg.qv_window))
        self._med_buf: Deque[float] = deque(maxlen=max(1, self.cfg.median_window))
        self._hampel_buf: Deque[float] = deque(maxlen=max(1, self.cfg.hampel_window))
        self._ema_v: Optional[float] = None
        self._last_good_v: Optional[float] = None
        self._last_good_ts: Optional[float] = None
        self._last_ts: Optional[float] = None
        self._consec_bad: int = 0
        self._total_samples: int = 0
        self._outlier_count: int = 0

    def reset(self) -> None:
        self._qv_buf.clear()
        self._med_buf.clear()
        self._hampel_buf.clear()
        self._ema_v = None
        self._last_good_v = None
        self._last_good_ts = None
        self._last_ts = None
        self._consec_bad = 0

    def voltage_to_servo_deg(self, volts: float) -> float:
        denom = self.cfg.v_at_0_deg - self.cfg.v_at_180_deg
        if not math.isfinite(volts) or abs(denom) < 0.05:
            return math.nan
        return (self.cfg.v_at_0_deg - volts) * 180.0 / denom

    def servo_deg_to_robot_deg(self, servo_deg: float) -> float:
        if not math.isfinite(servo_deg):
            return math.nan
        ratio = self.cfg.transmission_ratio if abs(self.cfg.transmission_ratio) > 1e-6 else 1.0
        return (
            self.cfg.servo_to_joint_sign * (servo_deg - self.cfg.servo_zero_ref_deg) / ratio
            + self.cfg.joint_zero_offset_deg
        )

    def update(self, raw_v: float, timestamp_s: float, raw_adc: int = -1) -> FilterSampleOutput:
        t0 = time.perf_counter_ns()
        self._total_samples += 1
        flags = AnomalyFlags.NONE

        dt = (timestamp_s - self._last_ts) if self._last_ts is not None else (1.0 / max(1.0, self.cfg.sample_rate_hz))
        if dt <= 1e-6:
            dt = 1.0 / max(1.0, self.cfg.sample_rate_hz)
        self._last_ts = timestamp_s

        # 1. Range & ADC saturation validation (never silently clamp invalid voltages!)
        if raw_adc >= 0 and (raw_adc <= self.cfg.adc_sat_low_counts or raw_adc >= self.cfg.adc_sat_high_counts):
            flags |= AnomalyFlags.ADC_SATURATED
        if not math.isfinite(raw_v) or raw_v < self.cfg.valid_min_v or raw_v > self.cfg.valid_max_v:
            flags |= AnomalyFlags.VOLTAGE_OUT_OF_RANGE

        raw_angle = self.voltage_to_servo_deg(raw_v) if (flags & AnomalyFlags.VOLTAGE_OUT_OF_RANGE) == 0 else math.nan

        if flags != AnomalyFlags.NONE:
            self._consec_bad += 1
            self._outlier_count += 1
            pers_fault = self._consec_bad >= self.cfg.persistent_fault_samples
            if pers_fault:
                flags |= AnomalyFlags.PERSISTENT_FAULT
            held_v = self._ema_v if (self._ema_v is not None and not pers_fault) else math.nan
            held_a = self.voltage_to_servo_deg(held_v) if math.isfinite(held_v) else math.nan
            proc_us = (time.perf_counter_ns() - t0) * 1e-3
            return FilterSampleOutput(
                timestamp_s=timestamp_s,
                raw_adc=raw_adc,
                raw_v=raw_v,
                median_v=math.nan,
                hampel_v=math.nan,
                filtered_v=held_v,
                raw_angle_deg=raw_angle,
                filtered_angle_deg=held_a,
                robot_joint_deg=self.servo_deg_to_robot_deg(held_a),
                outlier_flags=flags,
                valid=False,
                persistent_fault=pers_fault,
                alpha_used=0.0,
                proc_time_us=proc_us,
            )

        # 2. Adaptive Quiet-Valley Unipolar Ground-Bounce Rejector + Median Filter
        med_v = raw_v
        bounce_active = False
        if self.cfg.use_quiet_valley and self.cfg.qv_window >= 4:
            self._qv_buf.append(raw_v)
            if len(self._qv_buf) >= 4:
                sv = sorted(self._qv_buf)
                spread = sv[-2] - sv[1]
                if spread >= self.cfg.qv_bounce_spread_v:
                    bounce_active = True
                    flags |= AnomalyFlags.GROUND_BOUNCE
                    if (sv[1] - sv[0]) <= self.cfg.qv_valley_pair_v:
                        med_v = 0.5 * (sv[0] + sv[1])
                    elif self._last_good_v is not None and abs(sv[0] - self._last_good_v) <= self.cfg.qv_single_trust_v:
                        med_v = sv[0]
                    else:
                        med_v = sv[1]

        if bounce_active:
            if self.cfg.use_median and self.cfg.median_window > 1:
                self._med_buf.append(med_v)
        elif self.cfg.use_median and self.cfg.median_window > 1:
            self._med_buf.append(raw_v)
            med_v = float(statistics.median(self._med_buf))

        # 3. Optional Hampel Filter (median + MAD robust outlier detector, safe near-zero MAD)
        hampel_v = med_v
        if self.cfg.use_hampel and self.cfg.hampel_window >= 3:
            self._hampel_buf.append(med_v)
            if len(self._hampel_buf) >= 3:
                w_med = float(statistics.median(self._hampel_buf))
                abs_devs = [abs(x - w_med) for x in self._hampel_buf]
                mad = float(statistics.median(abs_devs))
                # Consistent estimator for Gaussian std: sigma_hat = 1.4826 * MAD
                sigma = max(1.4826 * mad, self.cfg.hampel_min_mad_v)
                if abs(med_v - w_med) > self.cfg.hampel_n_sigma * sigma:
                    flags |= AnomalyFlags.HAMPEL_OUTLIER
                    hampel_v = w_med

        # 4. Physical Plausibility Check (bounded dt catches sustained 100%-duty stall plateaus
        #    while preserving genuine physical motion up to ~500 deg/s).
        plausible_v = hampel_v
        if self.cfg.use_plausibility and self._last_good_v is not None and self._last_good_ts is not None:
            dt_good = min(self.cfg.max_plausibility_dt_s, max(dt, timestamp_s - self._last_good_ts))
            dv = hampel_v - self._last_good_v
            max_dv = max(self.cfg.max_single_step_jump_v, self.cfg.max_plausible_dv_dt_v_s * dt_good)
            if abs(dv) > max_dv:
                flags |= AnomalyFlags.PLAUSIBILITY_SPIKE
                self._consec_bad += 1
                self._outlier_count += 1
                pers_fault = self._consec_bad >= self.cfg.persistent_fault_samples
                if pers_fault:
                    flags |= AnomalyFlags.PERSISTENT_FAULT
                # Hold last validated voltage briefly during transient spike;
                # if persistent, invalidate measurement and trigger fault (never fake with target!)
                out_v = self._ema_v if (self._ema_v is not None and not pers_fault) else math.nan
                out_a = self.voltage_to_servo_deg(out_v) if math.isfinite(out_v) else math.nan
                proc_us = (time.perf_counter_ns() - t0) * 1e-3
                return FilterSampleOutput(
                    timestamp_s=timestamp_s,
                    raw_adc=raw_adc,
                    raw_v=raw_v,
                    median_v=med_v,
                    hampel_v=hampel_v,
                    filtered_v=out_v,
                    raw_angle_deg=raw_angle,
                    filtered_angle_deg=out_a,
                    robot_joint_deg=self.servo_deg_to_robot_deg(out_a),
                    outlier_flags=flags,
                    valid=not pers_fault,
                    persistent_fault=pers_fault,
                    alpha_used=0.0,
                    proc_time_us=proc_us,
                )

        if flags & (AnomalyFlags.HAMPEL_OUTLIER | AnomalyFlags.GROUND_BOUNCE):
            self._outlier_count += 1

        self._consec_bad = 0
        self._last_good_v = plausible_v
        self._last_good_ts = timestamp_s

        # 5. Adaptive EMA (alpha_stationary=0.15 -> alpha_moving=0.60)
        if self.cfg.use_adaptive_ema:
            if self._ema_v is None:
                self._ema_v = plausible_v
                alpha = 1.0
            else:
                innov = abs(plausible_v - self._ema_v)
                if innov <= self.cfg.motion_thresh_low_v:
                    alpha = self.cfg.alpha_stationary
                elif innov >= self.cfg.motion_thresh_high_v:
                    alpha = self.cfg.alpha_moving
                else:
                    frac = (innov - self.cfg.motion_thresh_low_v) / max(
                        1e-6, self.cfg.motion_thresh_high_v - self.cfg.motion_thresh_low_v
                    )
                    alpha = self.cfg.alpha_stationary + frac * (self.cfg.alpha_moving - self.cfg.alpha_stationary)
                self._ema_v = alpha * plausible_v + (1.0 - alpha) * self._ema_v
            filt_v = self._ema_v
        else:
            self._ema_v = plausible_v
            filt_v = plausible_v
            alpha = 1.0

        filt_angle = self.voltage_to_servo_deg(filt_v)
        proc_us = (time.perf_counter_ns() - t0) * 1e-3
        return FilterSampleOutput(
            timestamp_s=timestamp_s,
            raw_adc=raw_adc,
            raw_v=raw_v,
            median_v=med_v,
            hampel_v=hampel_v,
            filtered_v=filt_v,
            raw_angle_deg=raw_angle,
            filtered_angle_deg=filt_angle,
            robot_joint_deg=self.servo_deg_to_robot_deg(filt_angle),
            outlier_flags=flags,
            valid=True,
            persistent_fault=False,
            alpha_used=alpha,
            proc_time_us=proc_us,
        )


def build_named_pipelines(sample_rate_hz: float = 50.0) -> Dict[str, FeedbackFilterConfig]:
    """Return the 5 standard comparison pipelines (Section 6) + Median window sweep."""
    return {
        'raw': FeedbackFilterConfig(
            sample_rate_hz=sample_rate_hz,
            use_median=False, use_hampel=False, use_plausibility=False, use_adaptive_ema=False,
        ),
        'median_3': FeedbackFilterConfig(
            sample_rate_hz=sample_rate_hz,
            use_median=True, median_window=3, use_hampel=False, use_plausibility=False, use_adaptive_ema=False,
        ),
        'median_5': FeedbackFilterConfig(
            sample_rate_hz=sample_rate_hz,
            use_median=True, median_window=5, use_hampel=False, use_plausibility=False, use_adaptive_ema=False,
        ),
        'median_7': FeedbackFilterConfig(
            sample_rate_hz=sample_rate_hz,
            use_median=True, median_window=7, use_hampel=False, use_plausibility=False, use_adaptive_ema=False,
        ),
        'median_9': FeedbackFilterConfig(
            sample_rate_hz=sample_rate_hz,
            use_median=True, median_window=9, use_hampel=False, use_plausibility=False, use_adaptive_ema=False,
        ),
        'median5_ema': FeedbackFilterConfig(
            sample_rate_hz=sample_rate_hz,
            use_median=True, median_window=5, use_hampel=False, use_plausibility=False,
            use_adaptive_ema=True, alpha_stationary=0.25, alpha_moving=0.25,
        ),
        'median5_hampel7': FeedbackFilterConfig(
            sample_rate_hz=sample_rate_hz,
            use_median=True, median_window=5, use_hampel=True, hampel_window=7, hampel_n_sigma=3.0,
            use_plausibility=False, use_adaptive_ema=False,
        ),
        'median5_hampel7_aema': FeedbackFilterConfig(
            sample_rate_hz=sample_rate_hz,
            use_quiet_valley=False,
            use_median=True, median_window=5, use_hampel=True, hampel_window=7, hampel_n_sigma=3.0,
            use_plausibility=True, use_adaptive_ema=True, alpha_stationary=0.15, alpha_moving=0.60,
        ),
        'quiet_valley_hampel_aema': FeedbackFilterConfig(
            sample_rate_hz=sample_rate_hz,
            use_quiet_valley=True,
            qv_window=12 if sample_rate_hz >= 300.0 else 6,
            use_median=True, median_window=5, use_hampel=True, hampel_window=7, hampel_n_sigma=3.0,
            use_plausibility=True, use_adaptive_ema=True, alpha_stationary=0.15, alpha_moving=0.60,
            persistent_fault_samples=125 if sample_rate_hz >= 300.0 else 25,
        ),
    }


def estimate_filter_latency_ms(cfg: FeedbackFilterConfig) -> float:
    """Analytical + step-response group delay (ms) at cfg.sample_rate_hz."""
    dt_ms = 1000.0 / max(1.0, cfg.sample_rate_hz)
    delay = 0.0
    if cfg.use_quiet_valley:
        # Quiet-valley uses unbiased Median(5) when stationary (~4 ms @ 500 Hz), and
        # samples the lower envelope once per PWM cycle (~0.5 * qv_window * dt) under bounce.
        delay += 0.5 * (cfg.median_window - 1) * dt_ms
    elif cfg.use_median and cfg.median_window > 1:
        delay += 0.5 * (cfg.median_window - 1) * dt_ms
    if cfg.use_hampel and cfg.hampel_window >= 3:
        # Hampel passes non-outliers with zero delay; worst-case outlier replacement uses window median
        delay += 0.0  # nominal pass-through; report worst-case separately
    if cfg.use_adaptive_ema:
        # Moving-regime EMA group delay = (1 - alpha_mov) / alpha_mov * dt
        a = max(0.05, min(1.0, cfg.alpha_moving))
        delay += ((1.0 - a) / a) * dt_ms
    return delay
