"""Calibration, filtering, and kinematic rate/acceleration limiting for teleoperation."""

from dataclasses import dataclass
import math
from typing import Optional, Tuple


@dataclass(frozen=True)
class AxisTeleopConfig:
    joint_name: str = 'comm_test_gpio12'
    adc_min: int = 0
    adc_max: int = 4095
    rad_min: float = -1.57079632679
    rad_max: float = 1.57079632679
    rad_offset: float = 0.0
    inverted: bool = False
    ema_alpha: float = 0.25
    deadband_rad: float = 0.015
    max_velocity_rad_s: float = 1.5
    max_acceleration_rad_s2: float = 4.0


class SingleAxisTeleopPipeline:
    """Deterministic Master-to-Slave motion pipeline (calibration -> filter -> limits)."""

    def __init__(self, config: AxisTeleopConfig) -> None:
        if config.adc_max <= config.adc_min:
            raise ValueError('adc_max must be strictly greater than adc_min')
        if config.rad_max <= config.rad_min:
            raise ValueError('rad_max must be strictly greater than rad_min')
        if not (0.0 < config.ema_alpha <= 1.0):
            raise ValueError('ema_alpha must be in (0.0, 1.0]')
        if config.max_velocity_rad_s <= 0.0 or config.max_acceleration_rad_s2 <= 0.0:
            raise ValueError('velocity and acceleration limits must be positive')

        self._cfg = config
        self._filtered_rad: Optional[float] = None
        self._commanded_rad: Optional[float] = None
        self._velocity_rad_s: float = 0.0

    @property
    def commanded_rad(self) -> float:
        return 0.0 if self._commanded_rad is None else self._commanded_rad

    @property
    def velocity_rad_s(self) -> float:
        return self._velocity_rad_s

    def calibrate_adc_to_rad(self, raw_adc: int) -> float:
        """Map raw 12-bit potentiometer ADC value to calibrated radians within limits."""
        clamped_adc = max(self._cfg.adc_min, min(self._cfg.adc_max, int(raw_adc)))
        ratio = (clamped_adc - self._cfg.adc_min) / float(self._cfg.adc_max - self._cfg.adc_min)
        if self._cfg.inverted:
            ratio = 1.0 - ratio
        angle = self._cfg.rad_min + ratio * (self._cfg.rad_max - self._cfg.rad_min)
        angle += self._cfg.rad_offset
        return max(self._cfg.rad_min, min(self._cfg.rad_max, angle))

    def step(self, raw_adc: int, dt_sec: float) -> Tuple[float, float]:
        """Run one pipeline tick and return (master_measured_rad, safe_commanded_rad)."""
        if not math.isfinite(dt_sec) or dt_sec <= 0.0:
            raise ValueError('dt_sec must be finite and positive')

        measured_rad = self.calibrate_adc_to_rad(raw_adc)

        if self._filtered_rad is None or self._commanded_rad is None:
            self._filtered_rad = measured_rad
            self._commanded_rad = measured_rad
            self._velocity_rad_s = 0.0
            return measured_rad, self._commanded_rad

        # 1. Exponential moving average low-pass filter
        alpha = self._cfg.ema_alpha
        self._filtered_rad = alpha * measured_rad + (1.0 - alpha) * self._filtered_rad

        # 2. Deadband around current commanded position to suppress servo jitter
        error = self._filtered_rad - self._commanded_rad
        if abs(error) < self._cfg.deadband_rad:
            desired_vel = 0.0
        else:
            # Exact discrete-time braking velocity: v*dt + v^2 / (2*a) <= |error|
            a_max = self._cfg.max_acceleration_rad_s2
            a_dt = a_max * dt_sec
            max_stop_vel = max(0.0, -a_dt + math.sqrt(a_dt * a_dt + 2.0 * a_max * abs(error)))
            target_speed = min(self._cfg.max_velocity_rad_s, max_stop_vel, abs(error) / dt_sec)
            desired_vel = math.copysign(target_speed, error)

        # 3. Acceleration limiting
        max_dv = self._cfg.max_acceleration_rad_s2 * dt_sec
        dv = max(-max_dv, min(max_dv, desired_vel - self._velocity_rad_s))
        self._velocity_rad_s = max(
            -self._cfg.max_velocity_rad_s,
            min(self._cfg.max_velocity_rad_s, self._velocity_rad_s + dv),
        )

        # 4. Integrate & enforce hard joint position limits
        next_pos = self._commanded_rad + self._velocity_rad_s * dt_sec
        self._commanded_rad = max(self._cfg.rad_min, min(self._cfg.rad_max, next_pos))
        return measured_rad, self._commanded_rad

    def hold(self) -> None:
        """Zero velocity on Master timeout/fault while preserving last safe position."""
        self._velocity_rad_s = 0.0
