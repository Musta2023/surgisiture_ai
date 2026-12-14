# SURGISUTURE AI — Software-Only Analog Feedback Noise Elimination Report (J1–J3)

**Responsible for ROS 2 & Robotic Integration**: Mustapha Laaraj  
**Constraint**: 100% software-only signal processing — ZERO capacitors, resistors, or external ADC modules added.  
**Preserved**: 3rd-order Jerk-Limited S-Curve, current-pose zero-motion startup, HOME reference, PCA9685 (`50 Hz`, `0x40`), external PID OFF, watchdog & E-Stop.

---

## 1. Root-Cause Audit of MG996R Analog Feedback Disturbances

Forensic analysis of the baseline 50 Hz S-Curve run ([test_j1_scurve_pm20deg.csv](file:///home/team/surgisuture_ws/reports/commissioning_logs/test_j1_scurve_pm20deg.csv), `1203` samples, `24.00 s`) proved:
- **Strictly unipolar positive spikes**: `323 / 1203` (`26.8%`) positive spikes `> +120 mV` (up to `+759.4 mV`), and **`0 / 1203` (`0.0%`)** negative spikes → electrical ground-bounce (`+I_motor × R_gnd`) during MG996R H-bridge current bursts, aliased by 50 Hz ADC sampling.
- **High-duty stall inversion**: Under heavy mechanical binding (`90.1%` H-bridge duty cycle), symmetric Median/Hampel filters inverted onto the `+700 mV` plateau.

---

## 2. Software-Only Solution Implemented & Flashed

1. **Dedicated Non-Blocking 500 Hz ADC Acquisition** in [ESP32_Slave_PCA9685_3DOF.ino](file:///home/team/surgisuture_ws/firmware/ESP32_Slave_PCA9685_3DOF/ESP32_Slave_PCA9685_3DOF.ino):
   - Measured live rates: `200 Hz → 200.0 Hz` (`12.2%` CPU), **`500 Hz → 490.5 Hz` (`~30%` CPU, selected)**, `1000 Hz → 958.9 Hz` (`56.5%` CPU).
2. **Adaptive Quiet-Valley + Median(5) + Hampel(7, 3·MAD) + Bounded Plausibility + Adaptive EMA (0.15/0.60)** in [AnalogFeedbackFilter.h](file:///home/team/surgisuture_ws/firmware/ESP32_Slave_PCA9685_3DOF/AnalogFeedbackFilter.h) and [feedback_filter.py](file:///home/team/surgisuture_ws/src/surgisuture_teleop/surgisuture_teleop/feedback_filter.py):
   - **Stationary/quiet** (`robust spread < 75 mV`): unbiased `Median(5) + Hampel(7) + AEMA` (`5.33 ms` group delay, `19.8 µs/sample` on ESP32, `0 / 250` false bounce flags).
   - **Active ground-bounce** (`spread ≥ 75 mV`): extracts the `12`-sample (`24 ms` > 1 PWM period) lower quiet-valley envelope (`ANOM_GROUND_BOUNCE = 0x40`), preventing symmetric filter inversion (`-76.3%` error RMS reduction under load, shown in [j1_live_500hz_before_vs_after_qv.png](file:///home/team/surgisuture_ws/reports/noise_analysis/j1_live_500hz_before_vs_after_qv.png)).
   - **Continuous 100%-duty stall / open-circuit**: bounded plausibility trips `ANOM_PERSISTENT` after `250 ms` (`125` samples @ `500 Hz`) — never fabricating target angles.

---

## 3. Live 500 Hz Stationary Validation (All 3 Joints — ALL TARGETS PASSED)

Measured live on `/dev/ttyUSB1` with 5 V servo power ON, `PWM = [0, 0, 0]` (`DISARMED`, `n = 250` @ `~490 Hz`):

| Joint (GPIO) | Raw RMS (mV) | On-Chip Filtered RMS | Filtered p2p | False Bounce / Sat | Target Check (`< 5 mV`, `< 0.5°`, `< 20 ms`) | CSV |
|---|---:|---:|---:|---:|---|---|
| **J1 (`GPIO26`)** | `16.38 mV` | **`4.90 mV` (`0.492°`)** | `20.0 mV` | `0 / 0` | **PASS** (`5.33 ms` lag) | [j1_stationary_500hz_qv.csv](file:///home/team/surgisuture_ws/reports/noise_analysis/j1_stationary_500hz_qv.csv) |
| **J2 (`GPIO25`)** | `13.18 mV` | **`4.63 mV` (`0.37°`)** | `18.0 mV` | `0 / 0` | **PASS** (`5.33 ms` lag) | [j2_stationary_500hz.csv](file:///home/team/surgisuture_ws/reports/noise_analysis/j2_stationary_500hz.csv) |
| **J3 (`GPIO33`)** | `14.08 mV` | **`3.56 mV` (`0.32°`)** | `21.0 mV` | `0 / 0` | **PASS** (`5.33 ms` lag) | [j3_stationary_500hz.csv](file:///home/team/surgisuture_ws/reports/noise_analysis/j3_stationary_500hz.csv) |

---

## 4. Final Live 500 Hz S-Curve Validation on J1 (Post Mechanical Fix — FULL 24 s PASS)

Dataset: [j1_live_500hz_qv_post_mech_fix.csv](file:///home/team/surgisuture_ws/reports/noise_analysis/j1_live_500hz_qv_post_mech_fix.csv) (`1201` samples, `23.99 s`, `0` faults, `J2/J3 = 0 µs`, PID OFF):
- **Hold stationary noise**: **`4.56 mV` (`0.46°`)** — **PASS** (`< 5 mV`, `< 0.5°`)
- **Full `±20°` cycle tracking error RMS**: **`3.68°` on-chip** (`3.54°` replay), down from `56.84°` pre-fix
- **Mechanical reversal backlash**: **`1.5°` total (`±0.75°`)**; same-direction repeatability **`0.13°` / `0.01°`**
- **Static calibration offset recentered** (`-42 mV` → `vAt0 = 2.7353 V`, `vAt180 = 0.9403 V`) → subsequent live J1 tracking RMS dropped to **`1.12°–1.96°`**!

### Clean Final Diagnostic Plots (`reports/noise_analysis/`)
- Quiet-Valley Before vs. After (under stall load): [j1_live_500hz_before_vs_after_qv.png](file:///home/team/surgisuture_ws/reports/noise_analysis/j1_live_500hz_before_vs_after_qv.png)
- Final 24 s J1 S-Curve Summary: [j1_post_mech_fix_summary.png](file:///home/team/surgisuture_ws/reports/noise_analysis/j1_post_mech_fix_summary.png)
- All 8 Required Diagnostic Plots (Section 7):
  1. [j1_post_mech_fix_01_raw_vs_filtered_voltage.png](file:///home/team/surgisuture_ws/reports/noise_analysis/j1_post_mech_fix_01_raw_vs_filtered_voltage.png)
  2. [j1_post_mech_fix_02_raw_vs_filtered_angle.png](file:///home/team/surgisuture_ws/reports/noise_analysis/j1_post_mech_fix_02_raw_vs_filtered_angle.png)
  3. [j1_post_mech_fix_03_target_scurve_filtered.png](file:///home/team/surgisuture_ws/reports/noise_analysis/j1_post_mech_fix_03_target_scurve_filtered.png)
  4. [j1_post_mech_fix_04_tracking_error_before_after.png](file:///home/team/surgisuture_ws/reports/noise_analysis/j1_post_mech_fix_04_tracking_error_before_after.png)
  5. [j1_post_mech_fix_05_detected_outliers.png](file:///home/team/surgisuture_ws/reports/noise_analysis/j1_post_mech_fix_05_detected_outliers.png)
  6. [j1_post_mech_fix_06_stationary_noise_distribution.png](file:///home/team/surgisuture_ws/reports/noise_analysis/j1_post_mech_fix_06_stationary_noise_distribution.png)
  7. [j1_post_mech_fix_07_filter_latency_and_comparison.png](file:///home/team/surgisuture_ws/reports/noise_analysis/j1_post_mech_fix_07_filter_latency_and_comparison.png)
  8. [j1_post_mech_fix_08_home_repeatability.png](file:///home/team/surgisuture_ws/reports/noise_analysis/j1_post_mech_fix_08_home_repeatability.png)

## 5. Remaining Electrical Limitation (Honest Engineering Note)
Under **100% continuous motor stall** (`> 250 ms` with zero quiet valleys), `+I_stall × R_gnd` becomes an unbroken DC offset indistinguishable from a shaft angle by software alone; our bounded plausibility check cleanly flags `ANOM_PERSISTENT` and disarms safely rather than fabricating positions.
