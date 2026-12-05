import math
import pytest

from surgisuture_teleop.motion_pipeline import AxisTeleopConfig, SingleAxisTeleopPipeline


def test_adc_calibration_and_inversion():
    cfg = AxisTeleopConfig(
        adc_min=0,
        adc_max=4095,
        rad_min=-1.5,
        rad_max=1.5,
        inverted=False,
    )
    pipe = SingleAxisTeleopPipeline(cfg)
    assert math.isclose(pipe.calibrate_adc_to_rad(0), -1.5, abs_tol=1e-6)
    assert math.isclose(pipe.calibrate_adc_to_rad(4095), 1.5, abs_tol=1e-6)
    assert math.isclose(pipe.calibrate_adc_to_rad(2047), 0.0, abs_tol=1e-3)
    # Out-of-range ADC values must clamp safely
    assert math.isclose(pipe.calibrate_adc_to_rad(-100), -1.5, abs_tol=1e-6)
    assert math.isclose(pipe.calibrate_adc_to_rad(9999), 1.5, abs_tol=1e-6)

    inv_pipe = SingleAxisTeleopPipeline(
        AxisTeleopConfig(adc_min=0, adc_max=4095, rad_min=-1.5, rad_max=1.5, inverted=True)
    )
    assert math.isclose(inv_pipe.calibrate_adc_to_rad(0), 1.5, abs_tol=1e-6)
    assert math.isclose(inv_pipe.calibrate_adc_to_rad(4095), -1.5, abs_tol=1e-6)


def test_velocity_and_acceleration_limits_converge_smoothly():
    cfg = AxisTeleopConfig(
        adc_min=0,
        adc_max=4000,
        rad_min=-1.0,
        rad_max=1.0,
        ema_alpha=1.0,
        deadband_rad=0.005,
        max_velocity_rad_s=1.0,
        max_acceleration_rad_s2=2.0,
    )
    pipe = SingleAxisTeleopPipeline(cfg)
    dt = 0.02  # 50 Hz

    # Initialize at center (0.0 rad)
    measured, cmd = pipe.step(2000, dt)
    assert math.isclose(measured, 0.0, abs_tol=1e-6)
    assert math.isclose(cmd, 0.0, abs_tol=1e-6)

    # Step input to +1.0 rad: verify acceleration & velocity stay strictly bounded
    prev_cmd = cmd
    prev_vel = 0.0
    for _ in range(150):
        _, cmd = pipe.step(4000, dt)
        step_vel = (cmd - prev_cmd) / dt
        assert abs(step_vel) <= cfg.max_velocity_rad_s + 1e-6
        assert abs(step_vel - prev_vel) / dt <= cfg.max_acceleration_rad_s2 + 1e-3
        prev_vel = step_vel
        prev_cmd = cmd

    # Must converge close to +1.0 rad without overshoot
    assert 0.98 <= cmd <= 1.0


def test_deadband_suppresses_small_jitter():
    cfg = AxisTeleopConfig(
        adc_min=0,
        adc_max=4000,
        rad_min=-1.0,
        rad_max=1.0,
        ema_alpha=1.0,
        deadband_rad=0.05,
    )
    pipe = SingleAxisTeleopPipeline(cfg)
    _, start_cmd = pipe.step(2000, 0.02)
    # Small 0.01 rad perturbation inside deadband must not move commanded position
    _, next_cmd = pipe.step(2020, 0.02)
    assert math.isclose(next_cmd, start_cmd, abs_tol=1e-9)


def test_invalid_config_rejected():
    with pytest.raises(ValueError):
        SingleAxisTeleopPipeline(AxisTeleopConfig(adc_min=2000, adc_max=1000))
