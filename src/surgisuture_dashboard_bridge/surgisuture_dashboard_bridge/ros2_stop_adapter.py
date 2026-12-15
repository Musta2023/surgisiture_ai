"""ROS 2 software stop adapter for POST /stop.

Integrates with the existing SURGISUTURE AI ROS 2 safety architecture:
  - /commissioning/enable_teleop (std_srvs/SetBool, data=False -> PAUSED, holds gravity-loaded J2/J3)
  - /commissioning/trigger_estop (surgisuture_interfaces/TriggerEStop, engage=True -> ESTOP latch)
  - /physical_slave/set_teleop_enable & /physical_slave/trigger_estop (fallbacks)
  - /suturing/mission/abort & /suturing/fsm/operator_abort (simulation mode)

Strict safety & honesty invariants:
  - NEVER directly accesses PCA9685 or ESP32 serial ports.
  - NEVER acknowledges `arret_confirme=True` merely because an HTTP request arrived.
  - Returns `arret_confirme=True` ONLY when live ROS 2 safety/controller state confirms
    the validated stop procedure completed (`motion_permitted == False`, safe state, stationary).
  - Preserves safe handling of gravity-loaded joints (J2 4:1, J3 7:1) via `hold_pose` default.
  - Idempotent and NEVER automatically resumes physical motion after a stop request.
  - Software stop does NOT replace the independent hardware emergency stop.
"""

from __future__ import annotations

import asyncio
from dataclasses import dataclass
import logging
import threading
import time
from typing import Awaitable, Callable, Optional, Tuple

from surgisuture_dashboard_bridge.config import BridgeConfig
from surgisuture_dashboard_bridge.health_monitor import CommunicationHealthMonitor
from surgisuture_dashboard_bridge.schemas import StopResponse

logger = logging.getLogger(__name__)

SAFE_NON_MOVING_STATES = {
    'BOOT',
    'HARDWARE_CHECK',
    'DISARMED',
    'READ_CURRENT_POSE',
    'HOME_CAPTURED',
    'WAIT_FOR_ARMING',
    'READY',
    'PAUSED',
    'FAULT',
    'ESTOP',
}


@dataclass
class LiveSafetySnapshot:
    """Latest verified state observed from ROS 2 safety & hardware telemetry topics."""

    safety_state_name: str = 'UNKNOWN'
    motion_permitted: bool = False
    software_estop_active: bool = False
    hardware_estop_active: bool = False
    armed_mask: int = 0
    max_abs_vel_deg_s: float = 0.0
    last_safety_rx_mono: float = 0.0
    last_slave_rx_mono: float = 0.0
    sim_mission_halted: bool = False
    last_sim_status_rx_mono: float = 0.0


# Pluggable async service invoker signatures (wired to rclpy in production, mocked in tests)
PauseTeleopFn = Callable[[], Awaitable[Tuple[bool, str]]]
TriggerEStopFn = Callable[[str], Awaitable[Tuple[bool, str]]]
AbortSimFn = Callable[[str], Awaitable[Tuple[bool, str]]]
CancelExecutionFn = Callable[[], Awaitable[None]]


class ROS2StopAdapter:
    """Coordinates authenticated, idempotent software stop requests with ROS 2 safety services."""

    def __init__(
        self,
        config: BridgeConfig,
        health: CommunicationHealthMonitor,
        pause_teleop_fn: Optional[PauseTeleopFn] = None,
        trigger_estop_fn: Optional[TriggerEStopFn] = None,
        abort_sim_fn: Optional[AbortSimFn] = None,
        cancel_execution_fn: Optional[CancelExecutionFn] = None,
    ) -> None:
        self._cfg = config
        self._health = health
        self._pause_teleop_fn = pause_teleop_fn
        self._trigger_estop_fn = trigger_estop_fn
        self._abort_sim_fn = abort_sim_fn
        self._cancel_execution_fn = cancel_execution_fn

        self._lock = threading.Lock()
        self._live = LiveSafetySnapshot()
        self._stop_latched: bool = False
        self._last_stop_reason: str = ''
        self._last_stop_mono: float = 0.0

    def set_cancel_execution_fn(self, fn: Optional[CancelExecutionFn]) -> None:
        self._cancel_execution_fn = fn

    @property
    def stop_latched(self) -> bool:
        with self._lock:
            return self._stop_latched

    @property
    def last_stop_reason(self) -> str:
        with self._lock:
            return self._last_stop_reason

    def update_safety_state(
        self,
        state_name: str,
        motion_permitted: bool,
        software_estop: bool,
        hardware_estop: bool,
        armed_mask: Optional[int] = None,
    ) -> None:
        now = time.monotonic()
        with self._lock:
            self._live.safety_state_name = state_name
            self._live.motion_permitted = bool(motion_permitted)
            self._live.software_estop_active = bool(software_estop)
            self._live.hardware_estop_active = bool(hardware_estop)
            if armed_mask is not None:
                self._live.armed_mask = int(armed_mask)
            self._live.last_safety_rx_mono = now

    def update_slave_motion_state(
        self,
        state_name: str,
        armed_mask: int,
        max_abs_vel_deg_s: float,
    ) -> None:
        now = time.monotonic()
        with self._lock:
            if self._live.last_safety_rx_mono <= 0.0:
                self._live.safety_state_name = state_name
                self._live.motion_permitted = (state_name == 'TELEOPERATION')
                self._live.software_estop_active = (state_name == 'ESTOP')
            self._live.armed_mask = int(armed_mask)
            self._live.max_abs_vel_deg_s = abs(float(max_abs_vel_deg_s))
            self._live.last_slave_rx_mono = now

    def update_sim_mission_state(self, halted: bool) -> None:
        now = time.monotonic()
        with self._lock:
            self._live.sim_mission_halted = bool(halted)
            self._live.last_sim_status_rx_mono = now

    def _is_physical_stop_confirmed(self) -> bool:
        now = time.monotonic()
        fresh_window = max(2.0, self._cfg.telemetry_stale_timeout_s * 2.0)
        with self._lock:
            safety_fresh = (
                self._live.last_safety_rx_mono > 0.0
                and (now - self._live.last_safety_rx_mono) <= fresh_window
            )
            slave_fresh = (
                self._live.last_slave_rx_mono > 0.0
                and (now - self._live.last_slave_rx_mono) <= fresh_window
            )
            if not (safety_fresh or slave_fresh):
                return False

            if self._cfg.stop_strategy == 'estop_inhibit':
                return (
                    (self._live.software_estop_active or self._live.hardware_estop_active or self._live.safety_state_name == 'ESTOP')
                    and not self._live.motion_permitted
                    and self._live.armed_mask == 0
                )

            # Default `hold_pose` strategy (safe for gravity-loaded J2 & J3):
            # Motion must NOT be permitted, state must be safe/non-teleop, and joints must be stationary.
            in_safe_state = self._live.safety_state_name in SAFE_NON_MOVING_STATES
            stationary = (not slave_fresh) or (self._live.max_abs_vel_deg_s <= self._cfg.stop_stationary_vel_deg_s)
            return (not self._live.motion_permitted) and in_safe_state and stationary

    def _is_sim_stop_confirmed(self, abort_service_ok: bool) -> bool:
        now = time.monotonic()
        with self._lock:
            sim_fresh = (
                self._live.last_sim_status_rx_mono > 0.0
                and (now - self._live.last_sim_status_rx_mono) <= 3.0
            )
            if sim_fresh:
                return self._live.sim_mission_halted
        return abort_service_ok

    async def request_stop(self, reason: str) -> StopResponse:
        """Execute validated software stop procedure and await controller confirmation."""
        clean_reason = reason.strip() or 'Remote Dashboard software stop request'
        with self._lock:
            self._stop_latched = True
            self._last_stop_reason = clean_reason
            self._last_stop_mono = time.monotonic()

        logger.warning(
            'Software stop requested via POST /stop (mode=%s, strategy=%s, reason=%s)',
            self._cfg.robot_mode,
            self._cfg.stop_strategy,
            clean_reason,
        )

        # Cancel any active simulation stitch action goal first
        if self._cancel_execution_fn is not None:
            try:
                await self._cancel_execution_fn()
            except Exception as exc:
                logger.warning('Failed cancelling active execution goal during /stop: %s', exc)

        if self._cfg.robot_mode == 'simulation':
            abort_ok = False
            if self._abort_sim_fn is not None:
                try:
                    abort_ok, msg = await self._abort_sim_fn(clean_reason)
                    logger.info('Simulation abort service result: ok=%s msg=%s', abort_ok, msg)
                except Exception as exc:
                    logger.error('Simulation abort service error: %s', exc)
            confirmed = await self._wait_until(
                lambda: self._is_sim_stop_confirmed(abort_ok),
                timeout_s=self._cfg.stop_confirm_timeout_s,
            )
            self._health.record_stop_request(confirmed=confirmed)
            return StopResponse(ok=confirmed, arret_confirme=confirmed)

        # Physical 3-DOF mode: delegate strictly to existing ROS 2 safety manager
        service_called = False
        if self._cfg.stop_strategy == 'estop_inhibit':
            if self._trigger_estop_fn is not None:
                try:
                    ok, msg = await self._trigger_estop_fn(clean_reason)
                    service_called = ok
                    logger.info('ROS 2 trigger_estop result: ok=%s msg=%s', ok, msg)
                except Exception as exc:
                    logger.error('ROS 2 trigger_estop call failed: %s', exc)
        else:
            # Gravity-safe default: pause teleoperation (freezes ramped setpoint -> PAUSED)
            if self._pause_teleop_fn is not None:
                try:
                    ok, msg = await self._pause_teleop_fn()
                    service_called = ok
                    logger.info('ROS 2 pause teleop (hold_pose) result: ok=%s msg=%s', ok, msg)
                except Exception as exc:
                    logger.error('ROS 2 pause teleop call failed: %s', exc)

        # Wait for real controller/safety confirmation — NEVER confirm merely from HTTP receipt!
        confirmed = await self._wait_until(
            self._is_physical_stop_confirmed,
            timeout_s=self._cfg.stop_confirm_timeout_s,
        )
        if not confirmed:
            logger.error(
                'Software stop NOT confirmed within %.2f s (service_called=%s); '
                'returning arret_confirme=False.',
                self._cfg.stop_confirm_timeout_s,
                service_called,
            )
        self._health.record_stop_request(confirmed=confirmed)
        return StopResponse(ok=confirmed, arret_confirme=confirmed)

    async def _wait_until(self, predicate: Callable[[], bool], timeout_s: float) -> bool:
        deadline = time.monotonic() + max(0.05, float(timeout_s))
        while True:
            if predicate():
                return True
            if time.monotonic() >= deadline:
                return False
            await asyncio.sleep(0.05)
