"""ROS 2 stitch execution adapter for POST /execute_stitch.

Strict safety & honesty invariants:
  - Physical surgical stitch execution is UNCONDITIONALLY DISABLED during the current
    3-DOF physical commissioning phase (only J1, J2, J3 are physically operational;
    J4, J5, J6 and gripper are inactive).
  - Only explicit simulation mode (`robot_mode == "simulation"` AND
    `execution_mode == "simulation"`) may forward requests to the ROS 2 Gazebo
    `ExecuteSuturingStep` action server (`/suturing/execute_step`).
  - Simulation requests can NEVER reach the physical hardware controller.
  - Enforces duplicate `(run_id, stitch_id)` protection, timeout management, and
    cancellation on software stop.
  - NEVER fabricates successful execution results or synthetic mm accuracy metrics.
"""

from __future__ import annotations

import asyncio
from dataclasses import dataclass
import logging
import threading
import time
from typing import Awaitable, Callable, Optional, Set, Tuple

from surgisuture_dashboard_bridge.config import BridgeConfig
from surgisuture_dashboard_bridge.health_monitor import CommunicationHealthMonitor
from surgisuture_dashboard_bridge.ros2_stop_adapter import ROS2StopAdapter
from surgisuture_dashboard_bridge.schemas import ExecuteStitchRequest, ExecuteStitchResponse

logger = logging.getLogger(__name__)


@dataclass
class SimulationActionOutcome:
    """Real outcome returned by a ROS 2 ExecuteSuturingStep simulation action server."""

    accepted: bool
    succeeded: bool
    canceled: bool = False
    timed_out: bool = False
    collision: bool = False
    message: str = ''
    erreur_cible_mm: Optional[float] = None
    erreur_passage_mm: Optional[float] = None
    opening_before_mm: Optional[float] = None


# Async callback dispatched ONLY in Gazebo simulation mode to ROS 2 ExecuteSuturingStep action
SimActionDispatchFn = Callable[[ExecuteStitchRequest, float], Awaitable[SimulationActionOutcome]]
SimActionCancelFn = Callable[[], Awaitable[bool]]


class ROS2ExecutionAdapter:
    """Validates, guards, and adapts Dashboard POST /execute_stitch requests to ROS 2."""

    def __init__(
        self,
        config: BridgeConfig,
        health: CommunicationHealthMonitor,
        stop_adapter: ROS2StopAdapter,
        sim_action_dispatch_fn: Optional[SimActionDispatchFn] = None,
        sim_action_cancel_fn: Optional[SimActionCancelFn] = None,
        execute_timeout_s: float = 60.0,
    ) -> None:
        self._cfg = config
        self._health = health
        self._stop_adapter = stop_adapter
        self._sim_dispatch_fn = sim_action_dispatch_fn
        self._sim_cancel_fn = sim_action_cancel_fn
        self._execute_timeout_s = max(1.0, float(execute_timeout_s))

        self._lock = threading.Lock()
        self._seen_keys: Set[Tuple[str, int]] = set()
        self._active_key: Optional[Tuple[str, int]] = None
        self._active_task: Optional[asyncio.Task] = None

    @property
    def is_simulation_execution_enabled(self) -> bool:
        return self._cfg.robot_mode == 'simulation' and self._cfg.execution_mode == 'simulation'

    async def cancel_active_execution(self) -> None:
        """Cancel any in-flight simulation stitch execution when /stop is received."""
        if self._sim_cancel_fn is not None:
            try:
                await self._sim_cancel_fn()
            except Exception as exc:
                logger.warning('Error cancelling ROS 2 ExecuteSuturingStep goal: %s', exc)
        with self._lock:
            task = self._active_task
        if task is not None and not task.done():
            task.cancel()

    async def execute_stitch(self, req: ExecuteStitchRequest) -> Tuple[int, ExecuteStitchResponse]:
        """Handle POST /execute_stitch and return `(http_status_code, ExecuteStitchResponse)`."""
        # 1. Unconditional commissioning guard: physical 3-DOF execution is STRICTLY PROHIBITED
        if not self.is_simulation_execution_enabled:
            logger.warning(
                'Rejected POST /execute_stitch (run_id=%s, stitch_id=%d): '
                'physical execution disabled during 3-DOF commissioning (robot_mode=%s, execution_mode=%s).',
                req.run_id,
                req.stitch_id,
                self._cfg.robot_mode,
                self._cfg.execution_mode,
            )
            self._health.record_execute_request(rejected=True)
            return 409, ExecuteStitchResponse(
                ok=False,
                run_id=req.run_id,
                stitch_id=req.stitch_id,
                statut='refuse_commissioning_3dof',
                collision=False,
                arret_confirme=False,
                erreur_cible_mm=None,
                erreur_passage_mm=None,
                duree_s=None,
                opening_before_mm=None,
            )

        # 2. Respect software stop latch (never auto-resume after /stop)
        if self._stop_adapter.stop_latched:
            logger.warning(
                'Rejected POST /execute_stitch (run_id=%s, stitch_id=%d): software stop latch active.',
                req.run_id,
                req.stitch_id,
            )
            self._health.record_execute_request(rejected=True)
            return 409, ExecuteStitchResponse(
                ok=False,
                run_id=req.run_id,
                stitch_id=req.stitch_id,
                statut='refuse_arret_actif',
                collision=False,
                arret_confirme=True,
                erreur_cible_mm=None,
                erreur_passage_mm=None,
                duree_s=None,
                opening_before_mm=None,
            )

        # 3. Duplicate (run_id, stitch_id) & concurrent execution protection
        key = (req.run_id, req.stitch_id)
        with self._lock:
            if key in self._seen_keys:
                logger.warning('Rejected duplicate stitch execution request: %s', key)
                self._health.record_execute_request(rejected=True)
                return 409, ExecuteStitchResponse(
                    ok=False,
                    run_id=req.run_id,
                    stitch_id=req.stitch_id,
                    statut='duplique_refuse',
                    collision=False,
                    arret_confirme=False,
                    erreur_cible_mm=None,
                    erreur_passage_mm=None,
                    duree_s=None,
                    opening_before_mm=None,
                )
            if self._active_key is not None:
                logger.warning(
                    'Rejected concurrent stitch request %s while %s is active',
                    key,
                    self._active_key,
                )
                self._health.record_execute_request(rejected=True)
                return 409, ExecuteStitchResponse(
                    ok=False,
                    run_id=req.run_id,
                    stitch_id=req.stitch_id,
                    statut='occupe',
                    collision=False,
                    arret_confirme=False,
                    erreur_cible_mm=None,
                    erreur_passage_mm=None,
                    duree_s=None,
                    opening_before_mm=None,
                )
            self._seen_keys.add(key)
            self._active_key = key

        # 4. Verify ROS 2 simulation action dispatcher is wired and available
        if self._sim_dispatch_fn is None:
            with self._lock:
                self._active_key = None
            self._health.record_execute_request(rejected=True)
            return 503, ExecuteStitchResponse(
                ok=False,
                run_id=req.run_id,
                stitch_id=req.stitch_id,
                statut='action_indisponible',
                collision=False,
                arret_confirme=False,
                erreur_cible_mm=None,
                erreur_passage_mm=None,
                duree_s=None,
                opening_before_mm=None,
            )

        # 5. Dispatch asynchronously to Gazebo ExecuteSuturingStep action server
        t0 = time.monotonic()
        try:
            coro = self._sim_dispatch_fn(req, self._execute_timeout_s)
            task = asyncio.create_task(coro)
            with self._lock:
                self._active_task = task
            outcome = await asyncio.wait_for(task, timeout=self._execute_timeout_s)
        except asyncio.CancelledError:
            duree = round(time.monotonic() - t0, 3)
            self._health.record_execute_request(rejected=True)
            return 409, ExecuteStitchResponse(
                ok=False,
                run_id=req.run_id,
                stitch_id=req.stitch_id,
                statut='annule',
                collision=False,
                arret_confirme=True,
                erreur_cible_mm=None,
                erreur_passage_mm=None,
                duree_s=duree,
                opening_before_mm=None,
            )
        except asyncio.TimeoutError:
            duree = round(time.monotonic() - t0, 3)
            await self.cancel_active_execution()
            self._health.record_execute_request(rejected=True)
            return 504, ExecuteStitchResponse(
                ok=False,
                run_id=req.run_id,
                stitch_id=req.stitch_id,
                statut='timeout',
                collision=False,
                arret_confirme=True,
                erreur_cible_mm=None,
                erreur_passage_mm=None,
                duree_s=duree,
                opening_before_mm=None,
            )
        except Exception as exc:
            logger.error('Simulation ExecuteSuturingStep action error: %s', exc)
            self._health.record_execute_request(rejected=True)
            return 503, ExecuteStitchResponse(
                ok=False,
                run_id=req.run_id,
                stitch_id=req.stitch_id,
                statut='erreur_action',
                collision=False,
                arret_confirme=False,
                erreur_cible_mm=None,
                erreur_passage_mm=None,
                duree_s=round(time.monotonic() - t0, 3),
                opening_before_mm=None,
            )
        finally:
            with self._lock:
                self._active_key = None
                self._active_task = None

        duree = round(time.monotonic() - t0, 3)
        if not outcome.accepted:
            self._health.record_execute_request(rejected=True)
            return 503, ExecuteStitchResponse(
                ok=False,
                run_id=req.run_id,
                stitch_id=req.stitch_id,
                statut='action_indisponible',
                collision=outcome.collision,
                arret_confirme=False,
                erreur_cible_mm=None,
                erreur_passage_mm=None,
                duree_s=duree,
                opening_before_mm=None,
            )

        if outcome.canceled:
            self._health.record_execute_request(rejected=True)
            return 409, ExecuteStitchResponse(
                ok=False,
                run_id=req.run_id,
                stitch_id=req.stitch_id,
                statut='annule',
                collision=outcome.collision,
                arret_confirme=True,
                erreur_cible_mm=outcome.erreur_cible_mm,
                erreur_passage_mm=outcome.erreur_passage_mm,
                duree_s=duree,
                opening_before_mm=outcome.opening_before_mm,
            )

        self._health.record_execute_request(rejected=not outcome.succeeded)
        status_code = 200 if outcome.succeeded else 409
        return status_code, ExecuteStitchResponse(
            ok=outcome.succeeded,
            run_id=req.run_id,
            stitch_id=req.stitch_id,
            statut='termine' if outcome.succeeded else 'echec',
            collision=outcome.collision,
            arret_confirme=True,
            erreur_cible_mm=outcome.erreur_cible_mm,
            erreur_passage_mm=outcome.erreur_passage_mm,
            duree_s=duree,
            opening_before_mm=outcome.opening_before_mm,
        )
