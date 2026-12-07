"""Estados, eventos e registros de transição da máquina de estados da missão."""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum


class MissionState(str, Enum):
    """Estados explícitos compartilhados pelos Projetos 1 e 2 (Figura 3 / SPEC.md)."""

    INIT = "INIT"
    TAKEOFF = "TAKEOFF"
    SEARCH_OR_MOVE = "SEARCH_OR_MOVE"
    APPROACH = "APPROACH"
    HOLD = "HOLD"
    RETREAT = "RETREAT"
    WAIT_RECOVERY = "WAIT_RECOVERY"
    RETURN = "RETURN"
    SOFT_LANDING = "SOFT_LANDING"
    EMERGENCY_ABORT = "EMERGENCY_ABORT"
    COMPLETED = "COMPLETED"


class MissionEvent(str, Enum):
    """Eventos que governam as transições da máquina de estados."""

    START_MISSION = "START_MISSION"
    TAKEOFF_COMPLETE = "TAKEOFF_COMPLETE"
    TARGET_SELECTED = "TARGET_SELECTED"
    ENTERED_TOLERANCE = "ENTERED_TOLERANCE"
    LEFT_TOLERANCE = "LEFT_TOLERANCE"
    HOLD_COMPLETE = "HOLD_COMPLETE"
    RETREAT_COMPLETE = "RETREAT_COMPLETE"
    DETECTION_OR_ESTIMATE_LOST = "DETECTION_OR_ESTIMATE_LOST"
    RECOVERED = "RECOVERED"
    RECOVERY_TIMEOUT = "RECOVERY_TIMEOUT"
    ALL_TARGETS_COMPLETE = "ALL_TARGETS_COMPLETE"
    RETURN_COMPLETE = "RETURN_COMPLETE"
    OPERATOR_RETURN = "OPERATOR_RETURN"
    OPERATOR_LAND = "OPERATOR_LAND"
    AUTO_EMERGENCY_LAND = "AUTO_EMERGENCY_LAND"
    CRITICAL_FAILURE = "CRITICAL_FAILURE"
    TOUCHDOWN_CONFIRMED = "TOUCHDOWN_CONFIRMED"
    RESET = "RESET"


# Superestados da Figura 3 (docs/requisitos_missoes.pdf)
EXECUTION_STATES: frozenset[MissionState] = frozenset(
    {
        MissionState.SEARCH_OR_MOVE,
        MissionState.APPROACH,
        MissionState.HOLD,
        MissionState.RETREAT,
    }
)

ACTIVE_MISSION_STATES: frozenset[MissionState] = frozenset(
    {
        MissionState.TAKEOFF,
        *EXECUTION_STATES,
        MissionState.WAIT_RECOVERY,
    }
)


@dataclass(frozen=True)
class StateTransitionRecord:
    """Registro auditável de uma transição executada pela máquina de estados."""

    from_state: MissionState
    to_state: MissionState
    event: MissionEvent
    reason: str
    timestamp: float
