"""Unit tests for SURGISUTURE AI physical 3-DOF Master-Slave commissioning stack.

Pure software tests — zero serial port access and zero physical hardware commands.
"""

from __future__ import annotations

import csv
import math
import os

import pytest

from surgisuture_teleop.feedback_filter import (
    AnalogFeedbackFilter,
    AnomalyFlags,
    FeedbackFilterConfig,
    estimate_filter_latency_ms,
)
from surgisuture_teleop.hardware_safety_manager import HardwareSafetyStateMachine
from surgisuture_teleop.motion_pipeline import SCurveTrajectoryGenerator
from surgisuture_teleop.physical_teleop_mapper import (
    apply_hysteresis_deadband,
    compute_joint_space_mapping,
    compute_joint_workspace,
    compute_relative_slave_targets_deg,
)
from surgisuture_teleop.plot_telemetry import generate_commissioning_plots
from surgisuture_teleop.serial_protocol import (
    FaultBits,
    SafetyStateId,
    SpeedProfileId,
    build_slave_command_frame,
    compute_crc16_ccitt,
    decode_fault_bits,
    decode_frame,
    encode_frame,
    parse_hardware_status,
    parse_master_state,
    parse_pose_report,
    parse_slave_feedback,
)
from surgisuture_teleop.slave_serial_bridge import (
    servo_deg_to_robot_rad,
    servo_vel_deg_s_to_robot_rad_s,
)
from surgisuture_teleop.telemetry_logger import CSV_HEADER


def test_crc16_ccitt_reference_vector() -> None:
    assert compute_crc16_ccitt('123456789') == 0x29B1


def test_frame_encode_decode_and_corruption_rejection() -> None:
    frame = encode_frame('ID_REQ,42')
    assert frame.startswith('$ID_REQ,42*')
    assert frame.endswith('\n')

    payload, err = decode_frame(frame)
    assert err is None
    assert payload == 'ID_REQ,42'

    # Flip one character in payload -> CRC mismatch
    corrupted = frame.replace('42', '43')
    payload2, err2 = decode_frame(corrupted)
    assert payload2 is None
    assert err2 == 'crc_mismatch'


def test_parse_master_state_and_hardware_status() -> None:
    raw = 'MASTER_STATE,101,550000,1.25,-2.50,0.00,1650,1700,1600,2048,2100,2000,1,00,01'
    frame = parse_master_state(raw, rx_mono_ns=123, rx_wall_ns=456)
    assert frame is not None
    assert frame.seq == 101
    assert frame.rel_deg == [1.25, -2.50, 0.00]
    assert frame.mv == [1650, 1700, 1600]
    assert frame.cal_valid is True
    assert frame.sat_mask == 0

    hw_m = parse_hardware_status('HARDWARE_STATUS,MASTER,M3DOF_2.0.0,101,2,1,00,01,50.0,0')
    assert hw_m is not None
    assert hw_m.role == 'MASTER'
    assert hw_m.cal_valid is True

    # 4-DOF $MASTER_STATE (18 fields: J1, J2, J3, J6) backward-compatible parser check
    raw_4dof = 'MASTER_STATE,102,570000,1.25,-2.50,0.00,12.50,1650,1700,1600,1520,2048,2100,2000,1880,1,00,01'
    frame4 = parse_master_state(raw_4dof)
    assert frame4 is not None
    assert frame4.rel_deg == [1.25, -2.50, 0.00, 12.50]
    assert frame4.mv == [1650, 1700, 1600, 1520]
    assert frame4.raw_adc == [2048, 2100, 2000, 1880]
    assert frame4.cal_valid is True

    hw_s = parse_hardware_status('HARDWARE_STATUS,SLAVE,S3DOF_2.0.0,202,2,40,1,0,0000,0,0,250,1')
    assert hw_s is not None
    assert hw_s.role == 'SLAVE'
    assert hw_s.pca_ok is True
    assert hw_s.i2c_addr == 0x40
    assert hw_s.watchdog_ms == 250


def test_parse_slave_feedback_including_nan_and_pose_report() -> None:
    raw = (
        'SLAVE_FEEDBACK,55,900000,2,0,0002,100,1520,1480,'
        'NAN,90.50,94.00,NAN,90.50,94.00,0,0,0,0.00,0.12,-0.05,0'
    )
    fb = parse_slave_feedback(raw)
    assert fb is not None
    assert fb.state_id == SafetyStateId.DISARMED
    assert math.isnan(fb.meas_deg[0])
    assert fb.meas_deg[1] == pytest.approx(90.50)
    assert fb.pwm_us == [0, 0, 0]
    assert decode_fault_bits(fb.fault_mask) == ['ADC_J1']

    pose_raw = (
        'POSE_REPORT,7,1,1.5200,1.5210,0.0040,90.65,'
        '1.4900,1.4910,0.0035,93.29,1.5100,1.5105,0.0050,91.57'
    )
    rep = parse_pose_report(pose_raw)
    assert rep is not None
    assert rep.valid is True
    assert rep.est_angle_deg[0] == pytest.approx(90.65)
    assert rep.std_v[2] == pytest.approx(0.0050)


def test_build_slave_command_frame_crc_valid() -> None:
    wire = build_slave_command_frame(
        seq=77, active_mask=1, targets_deg=[92.5, 88.0, 91.25],
        profile_id=int(SpeedProfileId.COMMISSIONING), control_mode=0,
    )
    payload, err = decode_frame(wire)
    assert err is None
    assert payload == 'SLAVE_COMMAND,77,1,92.50,88.00,91.25,1,0'


def test_relative_mapping_zero_delta_and_envelope_clamp() -> None:
    home = [88.4, 94.2, 81.7]
    # Zero Master delta -> exact Slave HOME (no double HOME subtraction, no jump!)
    targets0, clamped0 = compute_relative_slave_targets_deg(
        master_rel_deg=[0.0, 0.0, 0.0],
        slave_home_deg=home,
        directions=[1.0, 1.0, -1.0],
        scales=[1.0, 1.0, 1.0],
        mech_min_deg=[15.0, 15.0, 15.0],
        mech_max_deg=[165.0, 165.0, 165.0],
        envelope_half_deg=[5.0, 5.0, 5.0],
    )
    assert targets0 == pytest.approx(home)
    assert clamped0 == [False, False, False]

    # Large Master delta -> strictly clamped to +/-5.0 deg commissioning envelope around HOME
    targets1, clamped1 = compute_relative_slave_targets_deg(
        master_rel_deg=[30.0, -25.0, 40.0],
        slave_home_deg=home,
        directions=[1.0, 1.0, -1.0],
        scales=[1.0, 1.0, 1.0],
        mech_min_deg=[15.0, 15.0, 15.0],
        mech_max_deg=[165.0, 165.0, 165.0],
        envelope_half_deg=[5.0, 5.0, 5.0],
    )
    assert targets1 == pytest.approx([home[0] + 5.0, home[1] - 5.0, home[2] - 5.0])
    assert clamped1 == [True, True, True]


def test_servo_shaft_to_robot_joint_coordinate_transform() -> None:
    # J1 direct drive (1:1): +10 deg servo above 90 ref -> +10 deg robot joint
    assert servo_deg_to_robot_rad(100.0, 1.0, 1.0, 90.0, 0.0) == pytest.approx(math.radians(10.0))
    # J2 planetary 4:1: +20 deg servo above 90 ref -> +5 deg robot joint
    assert servo_deg_to_robot_rad(110.0, 1.0, 4.0, 90.0, 0.0) == pytest.approx(math.radians(5.0))
    # J3 planetary 7:1 velocity: 7 deg/s servo -> 1 deg/s robot joint
    assert servo_vel_deg_s_to_robot_rad_s(7.0, 1.0, 7.0) == pytest.approx(math.radians(1.0))
    # Invalid NaN feedback stays NaN (never clamped into fake angle)
    assert math.isnan(servo_deg_to_robot_rad(math.nan, 1.0, 1.0, 90.0, 0.0))


def test_13_state_hardware_safety_fsm_invariants() -> None:
    fsm = HardwareSafetyStateMachine(arm_max_master_delta_deg=2.0)
    assert fsm.ctx.state == SafetyStateId.BOOT

    fsm.complete_boot()
    assert fsm.ctx.state == SafetyStateId.HARDWARE_CHECK

    # Fail hardware check if PCA missing -> FAULT
    ok, _ = fsm.evaluate_hardware_check(slave_connected=True, pca_ok=False, feedback_valid=True)
    assert not ok
    assert fsm.ctx.state == SafetyStateId.FAULT

    # Pass hardware check -> DISARMED
    ok, _ = fsm.evaluate_hardware_check(slave_connected=True, pca_ok=True, feedback_valid=True)
    assert ok
    assert fsm.ctx.state == SafetyStateId.DISARMED

    # Arming BEFORE Stage 3/4 pose & HOME capture MUST fail
    ok, msg = fsm.request_arm(joint_mask=1, operator_confirmed=True)
    assert not ok
    assert 'HOME' in msg

    # Stage 3 passive read -> Stage 4 capture HOME -> WAIT_FOR_ARMING
    assert fsm.begin_read_pose()[0]
    assert fsm.ctx.state == SafetyStateId.READ_CURRENT_POSE
    assert fsm.complete_read_pose(valid=True)[0]
    assert fsm.capture_slave_home()[0]
    assert fsm.ctx.state == SafetyStateId.WAIT_FOR_ARMING

    # Arming WITHOUT operator_confirmed MUST fail
    assert not fsm.request_arm(joint_mask=1, operator_confirmed=False)[0]

    # Arming with operator_confirmed=True for J1 -> ARMING -> READY
    assert fsm.request_arm(joint_mask=1, operator_confirmed=True)[0]
    assert fsm.ctx.state == SafetyStateId.ARMING
    fsm.confirm_armed_ready(armed_mask=1)
    assert fsm.ctx.state == SafetyStateId.READY

    # Teleop blocked if Master HOME not captured or delta too large
    fsm.ctx.master_connected = True
    fsm.ctx.master_home_captured = False
    assert not fsm.enable_teleoperation(True, 'PHYSICAL_TELEOP')[0]

    fsm.ctx.master_home_captured = True
    fsm.ctx.master_max_delta_deg = 5.0
    assert not fsm.enable_teleoperation(True, 'PHYSICAL_TELEOP')[0]

    fsm.ctx.master_max_delta_deg = 0.3
    assert fsm.enable_teleoperation(True, 'PHYSICAL_TELEOP')[0]
    assert fsm.ctx.state == SafetyStateId.TELEOPERATION

    # Speed profile change rejected while actively in TELEOPERATION
    assert not fsm.set_speed_profile(SpeedProfileId.SLOW)[0]

    # E-Stop latches ESTOP; releasing returns ONLY to DISARMED (never auto-arms!)
    assert fsm.trigger_estop(True, 'test estop')[0]
    assert fsm.ctx.state == SafetyStateId.ESTOP
    assert fsm.ctx.armed_mask == 0
    assert fsm.trigger_estop(False)[0]
    assert fsm.ctx.state == SafetyStateId.DISARMED
    assert fsm.ctx.armed_mask == 0


def test_plot_generator_with_temp_fixture(tmp_path) -> None:
    csv_path = os.path.join(tmp_path, 'unit_test_fixture.csv')
    with open(csv_path, 'w', newline='', encoding='utf-8') as f:
        w = csv.writer(f)
        w.writerow(CSV_HEADER)
        for k in range(5):
            t = k * 0.02
            w.writerow([
                1700000000.0 + t, t, k, k, k * 20000, k * 20000, 'TELEOPERATION', 1, '0x0000',
                'PHYSICAL_TELEOP', 1, 1,
                0.5 * k, 90.0, 90.0 + 0.5 * k, 90.0 + 0.1 * k, 90.0 + 0.09 * k, 1.52, 1500, 4.5, 0.01, 0.41,
                0.0, 92.0, 92.0, 92.0, 92.0, 1.50, 0, 0.0, 0.0, 0.0,
                0.0, 88.0, 88.0, 88.0, 88.0, 1.55, 0, 0.0, 0.0, 0.0,
            ])
    plots = generate_commissioning_plots(csv_path, str(tmp_path))
    assert len(plots) == 3
    for p in plots:
        assert os.path.exists(p) and os.path.getsize(p) > 1000


def test_s_curve_smooth_start_stop_and_bounds() -> None:
    dt = 0.02
    gen = SCurveTrajectoryGenerator(max_vel=5.0, max_acc=10.0, max_jerk=20.0)
    gen.reset(85.0)

    target = 105.0  # +20 deg move
    prev_acc = 0.0
    max_v = 0.0
    max_a = 0.0
    max_j = 0.0
    positions = []

    for _ in range(300):  # 6.0 s at 50 Hz
        p, v, a = gen.step(target, dt, lo=15.0, hi=165.0)
        j = abs(a - prev_acc) / dt
        prev_acc = a
        max_v = max(max_v, abs(v))
        max_a = max(max_a, abs(a))
        max_j = max(max_j, j)
        positions.append(p)

    # Zero overshoot, exact convergence, smooth start/stop, strict jerk/acc/vel bounds
    assert positions[-1] == pytest.approx(target, abs=0.02)
    assert max(positions) <= target + 0.05
    assert min(positions) >= 85.0 - 1e-6
    assert max_v <= 5.0 + 1e-3
    assert max_a <= 10.0 + 1e-3
    assert max_j <= 20.0 + 1e-2
    # Start acceleration must ramp smoothly from 0 (first tick acc <= max_jerk * dt = 0.4)
    gen2 = SCurveTrajectoryGenerator(max_vel=5.0, max_acc=10.0, max_jerk=20.0)
    gen2.reset(85.0)
    _, _, a1 = gen2.step(105.0, dt)
    assert abs(a1) <= 20.0 * dt + 1e-5


def test_analog_feedback_filter_spikes_mad_zero_and_persistent_fault() -> None:
    cfg = FeedbackFilterConfig(
        sample_rate_hz=500.0,
        median_window=5,
        use_hampel=True,
        hampel_window=7,
        hampel_n_sigma=3.0,
        use_plausibility=True,
        use_adaptive_ema=True,
        alpha_stationary=0.15,
        alpha_moving=0.60,
        persistent_fault_samples=10,
    )
    assert estimate_filter_latency_ms(cfg) < 20.0  # ~5.3 ms @ 500 Hz

    flt = AnalogFeedbackFilter(cfg)
    # 1. Near-zero MAD stationary stream (identical 1.880 V) must NOT false-flag outliers
    for k in range(12):
        out = flt.update(1.880, k * 0.002, raw_adc=2200)
        assert out.valid
        assert out.outlier_flags == AnomalyFlags.NONE

    # 2. Isolated +600 mV electrical spike must be rejected cleanly
    spike = flt.update(2.480, 12 * 0.002, raw_adc=2900)
    assert abs(spike.filtered_v - 1.880) < 0.015

    # 3. Persistent invalid/saturated ADC must trip persistent_fault and output NaN (never fake angle!)
    last = None
    for k in range(15):
        last = flt.update(0.100, (13 + k) * 0.002, raw_adc=0)
    assert last is not None
    assert last.persistent_fault is True
    assert not last.valid
    assert math.isnan(last.filtered_angle_deg)
    assert (last.outlier_flags & AnomalyFlags.ADC_SATURATED) != 0


def test_quiet_valley_rejects_high_duty_ground_bounce_and_detects_continuous_stall() -> None:
    cfg = FeedbackFilterConfig(
        sample_rate_hz=500.0,
        use_quiet_valley=True,
        qv_window=12,
        qv_bounce_spread_v=0.075,
        median_window=5,
        use_hampel=True,
        hampel_window=7,
        use_plausibility=True,
        use_adaptive_ema=True,
        persistent_fault_samples=40,
    )
    flt = AnalogFeedbackFilter(cfg)
    t = 0.0
    dt = 0.002

    # 1. Stationary warm-up at 1.870 V -> zero bounce flags, zero bias
    for _ in range(20):
        out = flt.update(1.870, t, raw_adc=2200)
        assert out.valid
        assert (out.outlier_flags & AnomalyFlags.GROUND_BOUNCE) == 0
        t += dt

    # 2. 80%-duty unipolar +700 mV ground bounce (8 samples at 2.570 V, 2 samples at 1.870 V per 20 ms)
    #    Symmetric median(5) would invert to 2.570 V; quiet-valley must stay glued to ~1.870 V!
    bounce_flagged = 0
    for cycle in range(10):
        for s in range(10):
            v = 1.870 if s in (0, 1) else 2.570
            out = flt.update(v, t, raw_adc=2800 if v > 2.2 else 2200)
            assert out.valid
            assert abs(out.filtered_v - 1.870) < 0.025, f"Inverted onto ground-bounce: {out.filtered_v}"
            if out.outlier_flags & AnomalyFlags.GROUND_BOUNCE:
                bounce_flagged += 1
            t += dt
    assert bounce_flagged > 50

    # 3. 100%-duty continuous stall plateau (zero valleys for > persistent_fault_samples) ->
    #    must hold briefly then trip PERSISTENT_FAULT (NEVER accept fake 2.570 V plateau!)
    last = None
    for _ in range(60):
        last = flt.update(2.570, t, raw_adc=3000)
        if last.valid and math.isfinite(last.filtered_v):
            assert abs(last.filtered_v - 1.870) < 0.050
        t += dt
    assert last is not None
    assert last.persistent_fault is True
    assert not last.valid
    assert math.isnan(last.filtered_v)
    assert (last.outlier_flags & AnomalyFlags.PERSISTENT_FAULT) != 0


def test_a_joint_space_gearbox_mapping_workspace_and_saturation() -> None:
    """Test A (Sections 6, 8, 9, 16): Verify 1:1 articulation gain, gearbox multiplication,
    asymmetric workspace math, negative transmission direction, and single-joint Master sat isolation.
    """
    # Centered servo HOME = [90, 90, 90], CAD gear ratios [1:1, 4:1, 7:1], wide envelope 75 deg
    for m_delta in (1.0, 2.0, 3.0, 5.0, -3.0):
        res = compute_joint_space_mapping(
            master_rel_pot_deg=[m_delta, m_delta, m_delta],
            servo_home_deg=[90.0, 90.0, 90.0],
            directions=[1.0, 1.0, -1.0],
            motion_scales=[1.0, 1.0, 1.0],
            gear_ratios=[1.0, 4.0, 7.0],
            transmission_directions=[1.0, 1.0, 1.0],
            servo_mech_min_deg=[15.0, 15.0, 15.0],
            servo_mech_max_deg=[165.0, 165.0, 165.0],
            envelope_half_servo_deg=[75.0, 75.0, 75.0],
        )
        # J1 (1:1): +m_delta deg shaft -> +m_delta deg joint (gain = 1.000)
        assert res.servo_target_clamped_deg[0] == pytest.approx(90.0 + 1.0 * m_delta)
        # J2 (4:1): +1->+4, +3->+12, +5->+20 deg servo shaft -> exactly +m_delta deg robot joint!
        assert res.servo_target_clamped_deg[1] == pytest.approx(90.0 + 4.0 * m_delta)
        # J3 (7:1, dir=-1): -7*m_delta deg servo shaft -> exactly -m_delta deg robot joint!
        assert res.servo_target_clamped_deg[2] == pytest.approx(90.0 - 7.0 * m_delta)
        assert res.clamped == [False, False, False]
        assert res.saturation_reasons == ['NONE', 'NONE', 'NONE']
        # Verify exact 1:1 articulation gain on unsaturated moves
        for i, d_sign in enumerate((1.0, 1.0, -1.0)):
            j_disp = res.slave_joint_target_clamped_deg[i] - res.slave_joint_home_deg[i]
            assert j_disp / (d_sign * m_delta) == pytest.approx(1.0, abs=1e-6)

    # Workspace & asymmetric limit check at actual recorded HOME [156.62, 138.23, 113.66]
    ws_j2 = compute_joint_workspace('joint_2', 138.23, 15.0, 165.0, 15.0, gear_ratio=4.0, transmission_direction=1.0)
    assert ws_j2.avail_pos_servo_mech_deg == pytest.approx(26.77, abs=1e-2)
    assert ws_j2.avail_pos_joint_mech_deg == pytest.approx(26.77 / 4.0, abs=1e-2)
    assert ws_j2.avail_neg_joint_mech_deg == pytest.approx(-123.23 / 4.0, abs=1e-2)
    assert ws_j2.avail_pos_joint_eff_deg == pytest.approx(15.0 / 4.0, abs=1e-2)

    # Negative transmission direction flips positive/negative joint travel cleanly
    ws_neg = compute_joint_workspace('joint_2', 138.23, 15.0, 165.0, 75.0, gear_ratio=4.0, transmission_direction=-1.0)
    assert ws_neg.avail_pos_joint_mech_deg == pytest.approx(123.23 / 4.0, abs=1e-2)
    assert ws_neg.avail_neg_joint_mech_deg == pytest.approx(-26.77 / 4.0, abs=1e-2)

    # Explicit saturation reason reporting: J1 hits SERVO_MECH_MAX (165), J2 hits COMMISSIONING_ENVELOPE_MAX (153.23)
    sat_res = compute_joint_space_mapping(
        master_rel_pot_deg=[20.0, 10.0, 0.0],
        servo_home_deg=[156.62, 138.23, 113.66],
        directions=[1.0, 1.0, -1.0],
        motion_scales=[1.0, 1.0, 1.0],
        gear_ratios=[1.0, 4.0, 7.0],
        transmission_directions=[1.0, 1.0, 1.0],
        servo_mech_min_deg=[15.0, 15.0, 15.0],
        servo_mech_max_deg=[165.0, 165.0, 165.0],
        envelope_half_servo_deg=[15.0, 15.0, 15.0],
    )
    assert sat_res.saturation_reasons[0] == 'SERVO_MECH_MAX'
    assert sat_res.servo_target_clamped_deg[0] == pytest.approx(165.0)
    assert sat_res.saturation_reasons[1] == 'COMMISSIONING_ENVELOPE_MAX'
    assert sat_res.servo_target_clamped_deg[1] == pytest.approx(153.23)

    # Single-joint Master ADC saturation isolation (fixes t=44.7s global freeze!):
    # J1 saturated (sat_mask=0x01) -> J1 holds prev target; J2 & J3 keep tracking normally!
    iso = compute_joint_space_mapping(
        master_rel_pot_deg=[25.0, 2.0, -1.0],
        servo_home_deg=[156.0, 138.0, 113.0],
        directions=[1.0, 1.0, -1.0],
        motion_scales=[1.0, 1.0, 1.0],
        gear_ratios=[1.0, 4.0, 7.0],
        transmission_directions=[1.0, 1.0, 1.0],
        servo_mech_min_deg=[15.0, 15.0, 15.0],
        servo_mech_max_deg=[165.0, 165.0, 165.0],
        envelope_half_servo_deg=[30.0, 30.0, 30.0],
        master_sat_mask=0x01,
        prev_valid_servo_targets_deg=[160.0, 138.0, 113.0],
    )
    assert iso.saturation_reasons[0] == 'MASTER_ADC_SATURATED_J1'
    assert iso.servo_target_clamped_deg[0] == pytest.approx(160.0)
    assert iso.saturation_reasons[1] == 'NONE'
    assert iso.servo_target_clamped_deg[1] == pytest.approx(146.0)  # 138 + 4*2
    assert iso.saturation_reasons[2] == 'NONE'
    assert iso.servo_target_clamped_deg[2] == pytest.approx(120.0)  # 113 + (-1)*7*(-1)


def test_d_e_continuous_online_scurve_target_updates_and_reversal() -> None:
    """Tests D & E (Sections 11 & 16): Continuous target updates before trajectory completion
    and mid-motion direction reversal preserve C2 continuity and strict vel/acc/jerk bounds.
    """
    gen = SCurveTrajectoryGenerator(max_vel=5.0, max_acc=10.0, max_jerk=20.0)
    gen.reset(90.0)
    dt = 0.02
    prev_p, prev_v, prev_a = 90.0, 0.0, 0.0

    # Phase 1: Ramp toward 105 deg for 1.5 s, then update target continuously upward to 112 deg mid-flight
    for k in range(250):
        t = k * dt
        if t < 1.2:
            tgt = 105.0
        elif t < 2.2:
            tgt = 112.0  # Updated BEFORE reaching 105 deg! Must NOT drop velocity to 0!
        else:
            tgt = 96.0   # Mid-motion direction reversal!
        p, v, a = gen.step(tgt, dt, lo=15.0, hi=165.0)
        j = abs(a - prev_a) / dt
        assert abs(v) <= 5.0 + 1e-3
        assert abs(a) <= 10.0 + 1e-3
        assert j <= 20.0 + 1e-2
        assert abs(p - prev_p) <= 5.0 * dt + 1e-3  # No position jump
        if 1.2 <= t < 1.3:
            assert v > 1.0  # Preserved forward momentum on mid-flight target update!
        prev_p, prev_v, prev_a = p, v, a

    # Settle at reversed target 96.0 deg
    for _ in range(300):
        p, v, a = gen.step(96.0, dt, lo=15.0, hi=165.0)
    assert p == pytest.approx(96.0, abs=0.02)
    assert abs(v) < 0.05


def test_master_hysteresis_deadband_kills_jitter_without_step_jumps() -> None:
    lat = [0.0, 0.0, 0.0]
    # Noise within +-1.0 deg (+-12 mV) -> ZERO output movement!
    for jitter in (0.3, -0.7, 0.95, -0.99, 0.4, -0.2):
        lat = apply_hysteresis_deadband([jitter, -jitter, jitter * 0.5], lat, deadband_deg=1.0)
        assert lat == [0.0, 0.0, 0.0]

    # Moving smoothly past 1.0 deg -> continuous C0 exit (NO 8 deg staircase jump!)
    lat = apply_hysteresis_deadband([1.2, 0.5, -1.5], lat, deadband_deg=1.0)
    assert lat[0] == pytest.approx(0.2)
    assert lat[1] == pytest.approx(0.0)
    assert lat[2] == pytest.approx(-0.5)

    # Stopping at 1.2 deg with +-0.6 deg jitter -> stays completely frozen at 0.2 deg!
    for jitter in (1.2, 0.9, 1.15, 0.5, 1.1):
        lat = apply_hysteresis_deadband([jitter, 0.0, -1.5], lat, deadband_deg=1.0)
        assert lat[0] == pytest.approx(0.2)


def test_4dof_slave_protocol_and_j6_gear_ratio_lock() -> None:
    """Verify 4-DOF [J1, J2, J3, J6] Slave wire codecs and refusal when J6 gear ratio is unconfirmed."""
    # 4-DOF SLAVE_FEEDBACK (27 fields) with ADC_J6 fault (0x1000)
    raw4 = (
        'SLAVE_FEEDBACK,88,1200000,2,0,1000,1520,1480,1500,0,'
        '90.00,92.50,88.00,NAN,90.00,92.50,88.00,NAN,0,0,0,0,0.00,0.00,0.00,0.00,1'
    )
    fb4 = parse_slave_feedback(raw4)
    assert fb4 is not None
    assert len(fb4.meas_deg) == 4
    assert fb4.meas_deg[0] == pytest.approx(90.0)
    assert math.isnan(fb4.meas_deg[3])
    assert decode_fault_bits(fb4.fault_mask) == ['ADC_J6']

    # 4-DOF POSE_REPORT (19 fields)
    pr4 = parse_pose_report(
        'POSE_REPORT,9,1,1.50,1.50,0.003,90.0,1.49,1.49,0.003,91.0,'
        '1.51,1.51,0.004,89.0,1.55,1.55,0.002,85.0'
    )
    assert pr4 is not None
    assert len(pr4.est_angle_deg) == 4
    assert pr4.est_angle_deg[3] == pytest.approx(85.0)

    # 4-DOF SLAVE_COMMAND (4 targets, 4-bit mask)
    wire4 = build_slave_command_frame(
        seq=99, active_mask=0x0F, targets_deg=[90.0, 91.0, 92.0, 88.5],
        profile_id=int(SpeedProfileId.ULTRA_SLOW), control_mode=0,
    )
    payload4, err4 = decode_frame(wire4)
    assert err4 is None
    assert payload4 == 'SLAVE_COMMAND,99,15,90.00,91.00,92.00,88.50,0,0'

    # Physical 4-DOF mapping MUST refuse when J6 transmission ratio is None (unconfirmed)
    with pytest.raises(ValueError):
        compute_joint_space_mapping(
            master_rel_pot_deg=[1.0, 1.0, 1.0, 1.0],
            servo_home_deg=[90.0, 90.0, 90.0, 90.0],
            directions=[1.0, 1.0, -1.0, 1.0],
            motion_scales=[1.0, 1.0, 1.0, 1.0],
            gear_ratios=[1.0, 4.0, 7.0, None],  # type: ignore[list-item]
            transmission_directions=[1.0, 1.0, 1.0, 1.0],
            servo_mech_min_deg=[15.0, 15.0, 15.0, 15.0],
            servo_mech_max_deg=[165.0, 165.0, 165.0, 165.0],
            envelope_half_servo_deg=[5.0, 5.0, 5.0, 2.0],
        )

    # Once J6 ratio is confirmed (e.g. 1.0 in future commissioning), 4-DOF mapping succeeds cleanly
    res4 = compute_joint_space_mapping(
        master_rel_pot_deg=[2.0, 1.0, -1.0, 1.5],
        servo_home_deg=[90.0, 90.0, 90.0, 90.0],
        directions=[1.0, 1.0, -1.0, 1.0],
        motion_scales=[1.0, 1.0, 1.0, 1.0],
        gear_ratios=[1.0, 4.0, 7.0, 1.0],
        transmission_directions=[1.0, 1.0, 1.0, 1.0],
        servo_mech_min_deg=[15.0, 15.0, 15.0, 15.0],
        servo_mech_max_deg=[165.0, 165.0, 165.0, 165.0],
        envelope_half_servo_deg=[15.0, 15.0, 15.0, 2.0],
    )
    assert [w.joint_name for w in res4.workspaces] == ['joint_1', 'joint_2', 'joint_3', 'joint_6']
    assert res4.servo_target_clamped_deg == pytest.approx([92.0, 94.0, 97.0, 91.5])

