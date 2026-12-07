"""Deterministic 20-state supervised suturing FSM engine (States 00..19)."""

from dataclasses import dataclass, field
from enum import IntEnum
import time
from typing import Dict, List, Optional, Tuple


class MissionState(IntEnum):
    INITIALIZATION = 0
    GO_HOME = 1
    DETECT_NEEDLE = 2
    APPROACH_NEEDLE = 3
    PICK_NEEDLE = 4
    VERIFY_GRASP = 5
    RETRACT_NEEDLE = 6
    DETECT_INCISION = 7
    GENERATE_TARGETS = 8
    APPROACH_TARGET = 9
    ALIGN_NEEDLE = 10
    SUTURE_PAIR = 11
    VERIFY_RESULT = 12
    REPOSITION_NEEDLE = 13
    REGRASP_NEEDLE = 14
    NEXT_PAIR = 15
    DEPOSIT_NEEDLE = 16
    RETURN_HOME = 17
    MISSION_COMPLETE = 18
    ERROR_RECOVERY = 19


@dataclass
class StateSpec:
    state: MissionState
    objective: str
    timeout_sec: float
    entry_conditions: List[str]
    exit_conditions: List[str]
    success_criteria: str
    failure_criteria: str
    episode_tag: str


@dataclass
class TransitionRecord:
    timestamp: float
    from_state: str
    to_state: str
    reason: str
    pair_index: int


class SuturingStateMachine:
    """20-state supervised FSM with timeouts, collision guard, and operator abort/recovery."""

    def __init__(
        self,
        specs: Dict[MissionState, StateSpec],
        target_pair_count: int = 2,
        require_operator_approval: bool = False,
    ) -> None:
        self.specs = specs
        self.target_pair_count = max(1, int(target_pair_count))
        self.require_operator_approval = bool(require_operator_approval)

        self.state: MissionState = MissionState.INITIALIZATION
        self.state_entered_at: float = time.monotonic()
        self.active_pair_index: int = 0
        self.operator_approved: bool = not self.require_operator_approval
        self.last_error: str = ''
        self.motion_halted: bool = False
        self.history: List[TransitionRecord] = []

    def _transition(self, target: MissionState, reason: str, now: Optional[float] = None) -> MissionState:
        t = time.monotonic() if now is None else now
        rec = TransitionRecord(
            timestamp=t,
            from_state=f'{int(self.state):02d}_{self.state.name}',
            to_state=f'{int(target):02d}_{target.name}',
            reason=reason,
            pair_index=self.active_pair_index,
        )
        self.history.append(rec)
        self.state = target
        self.state_entered_at = t
        if target == MissionState.ERROR_RECOVERY:
            self.motion_halted = True
            self.last_error = reason
        elif target == MissionState.GO_HOME:
            self.motion_halted = False
            self.last_error = ''
        if target == MissionState.ALIGN_NEEDLE and self.require_operator_approval:
            self.operator_approved = False
        return self.state

    def check_timeout(self, now: Optional[float] = None) -> bool:
        """Transition to ERROR_RECOVERY if current state exceeded its configured timeout."""
        if self.state in (MissionState.MISSION_COMPLETE, MissionState.ERROR_RECOVERY):
            return False
        t = time.monotonic() if now is None else now
        spec = self.specs[self.state]
        if spec.timeout_sec > 0.0 and (t - self.state_entered_at) > spec.timeout_sec:
            self._transition(
                MissionState.ERROR_RECOVERY,
                f'Timeout ({spec.timeout_sec:.1f}s) in state {self.state.name}',
                now=t,
            )
            return True
        return False

    def trigger_collision(self, detail: str, now: Optional[float] = None) -> MissionState:
        return self._transition(MissionState.ERROR_RECOVERY, f'Collision: {detail}', now=now)

    def operator_abort(self, reason: str = 'Operator emergency interrupt', now: Optional[float] = None) -> MissionState:
        return self._transition(MissionState.ERROR_RECOVERY, f'Operator abort: {reason}', now=now)

    def operator_approve(self) -> None:
        self.operator_approved = True

    def operator_recover(self, now: Optional[float] = None) -> Tuple[bool, str]:
        if self.state != MissionState.ERROR_RECOVERY:
            return False, f'Not in ERROR_RECOVERY (current: {self.state.name})'
        self._transition(MissionState.GO_HOME, 'Operator cleared fault -> returning GO_HOME', now=now)
        return True, 'Recovered to 01_GO_HOME'

    def advance(self, condition_ok: bool = True, failure_reason: str = '', now: Optional[float] = None) -> MissionState:
        """Evaluate exit condition for the current state and advance cleanly along the 20-state workflow."""
        if self.state in (MissionState.MISSION_COMPLETE, MissionState.ERROR_RECOVERY):
            return self.state
        if self.check_timeout(now=now):
            return self.state
        if not condition_ok:
            return self._transition(
                MissionState.ERROR_RECOVERY,
                failure_reason or f'Failure criteria triggered in {self.state.name}',
                now=now,
            )

        s = self.state
        if s == MissionState.ALIGN_NEEDLE and self.require_operator_approval and not self.operator_approved:
            return self.state  # Hold cleanly awaiting operator confirmation

        linear_next = {
            MissionState.INITIALIZATION: MissionState.GO_HOME,
            MissionState.GO_HOME: MissionState.DETECT_NEEDLE,
            MissionState.DETECT_NEEDLE: MissionState.APPROACH_NEEDLE,
            MissionState.APPROACH_NEEDLE: MissionState.PICK_NEEDLE,
            MissionState.PICK_NEEDLE: MissionState.VERIFY_GRASP,
            MissionState.VERIFY_GRASP: MissionState.RETRACT_NEEDLE,
            MissionState.RETRACT_NEEDLE: MissionState.DETECT_INCISION,
            MissionState.DETECT_INCISION: MissionState.GENERATE_TARGETS,
            MissionState.GENERATE_TARGETS: MissionState.APPROACH_TARGET,
            MissionState.APPROACH_TARGET: MissionState.ALIGN_NEEDLE,
            MissionState.ALIGN_NEEDLE: MissionState.SUTURE_PAIR,
            MissionState.SUTURE_PAIR: MissionState.VERIFY_RESULT,
            MissionState.REPOSITION_NEEDLE: MissionState.REGRASP_NEEDLE,
            MissionState.REGRASP_NEEDLE: MissionState.NEXT_PAIR,
            MissionState.DEPOSIT_NEEDLE: MissionState.RETURN_HOME,
            MissionState.RETURN_HOME: MissionState.MISSION_COMPLETE,
        }

        if s == MissionState.VERIFY_RESULT:
            if self.active_pair_index + 1 < self.target_pair_count:
                return self._transition(
                    MissionState.REPOSITION_NEEDLE,
                    f'Pair {self.active_pair_index} verified -> repositioning needle for next pair',
                    now=now,
                )
            return self._transition(
                MissionState.DEPOSIT_NEEDLE,
                f'All {self.target_pair_count} suture pairs completed -> depositing needle',
                now=now,
            )

        if s == MissionState.NEXT_PAIR:
            self.active_pair_index += 1
            return self._transition(
                MissionState.APPROACH_TARGET,
                f'Selected pair {self.active_pair_index} -> approaching next target',
                now=now,
            )

        return self._transition(linear_next[s], f'{s.name} success criteria met', now=now)


def load_fsm_from_yaml(yaml_dict: dict) -> SuturingStateMachine:
    mcfg = yaml_dict.get('mission', {})
    specs: Dict[MissionState, StateSpec] = {}
    for code_str, sc in yaml_dict['states'].items():
        ms = MissionState(int(code_str))
        specs[ms] = StateSpec(
            state=ms,
            objective=str(sc['objective']),
            timeout_sec=float(sc['timeout_sec']),
            entry_conditions=list(sc['entry_conditions']),
            exit_conditions=list(sc['exit_conditions']),
            success_criteria=str(sc['success_criteria']),
            failure_criteria=str(sc['failure_criteria']),
            episode_tag=str(sc['episode_tag']),
        )
    return SuturingStateMachine(
        specs=specs,
        target_pair_count=int(mcfg.get('target_pair_count', 2)),
        require_operator_approval=bool(mcfg.get('require_operator_approval', False)),
    )
