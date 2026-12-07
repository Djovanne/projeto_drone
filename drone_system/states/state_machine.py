"""Máquina de estados explícita e orientada a eventos (compartilhada entre P1 e P2).

Implementa a tabela formal de transições derivada da Figura 3 de
`docs/requisitos_missoes.pdf` e da Seção 4.3 de `docs/SPEC.md`:
- Eventos inesperados para o estado atual são registrados e ignorados.
- O temporizador contínuo de `HOLD` (60 s) é zerado ao entrar em `HOLD` e ao sair
  da tolerância/faixa (`LEFT_TOLERANCE`) ou perder o alvo.
- Qualquer falha crítica durante `ACTIVE_MISSION` ou `RETURN` leva imediatamente a
  `EMERGENCY_ABORT`.
"""

from __future__ import annotations

from collections import deque
import logging
import time
from typing import Callable, Optional

from states.events import (
    ACTIVE_MISSION_STATES,
    EXECUTION_STATES,
    MissionEvent,
    MissionState,
    StateTransitionRecord,
)

logger = logging.getLogger(__name__)


def _build_transition_table() -> dict[tuple[MissionState, MissionEvent], MissionState]:
    table: dict[tuple[MissionState, MissionEvent], MissionState] = {
        # Inicialização / Espera
        (MissionState.INIT, MissionEvent.START_MISSION): MissionState.TAKEOFF,
        # Decolagem
        (MissionState.TAKEOFF, MissionEvent.TAKEOFF_COMPLETE): MissionState.SEARCH_OR_MOVE,
        # Subestados de Execução da Missão
        (MissionState.SEARCH_OR_MOVE, MissionEvent.TARGET_SELECTED): MissionState.APPROACH,
        (MissionState.APPROACH, MissionEvent.ENTERED_TOLERANCE): MissionState.HOLD,
        (MissionState.HOLD, MissionEvent.LEFT_TOLERANCE): MissionState.APPROACH,
        (MissionState.HOLD, MissionEvent.HOLD_COMPLETE): MissionState.RETREAT,
        (MissionState.RETREAT, MissionEvent.RETREAT_COMPLETE): MissionState.SEARCH_OR_MOVE,
        # Recuperação (WAIT_RECOVERY)
        (MissionState.WAIT_RECOVERY, MissionEvent.RECOVERED): MissionState.SEARCH_OR_MOVE,
        (MissionState.WAIT_RECOVERY, MissionEvent.RECOVERY_TIMEOUT): MissionState.SEARCH_OR_MOVE,
        # Retorno e Pouso Suave
        (MissionState.RETURN, MissionEvent.RETURN_COMPLETE): MissionState.SOFT_LANDING,
        (MissionState.RETURN, MissionEvent.OPERATOR_LAND): MissionState.SOFT_LANDING,
        (MissionState.RETURN, MissionEvent.CRITICAL_FAILURE): MissionState.EMERGENCY_ABORT,
        # Término seguro / Abortar emergência
        (MissionState.EMERGENCY_ABORT, MissionEvent.AUTO_EMERGENCY_LAND): MissionState.SOFT_LANDING,
        (MissionState.EMERGENCY_ABORT, MissionEvent.OPERATOR_LAND): MissionState.SOFT_LANDING,
        (MissionState.EMERGENCY_ABORT, MissionEvent.OPERATOR_RETURN): MissionState.RETURN,
        (MissionState.EMERGENCY_ABORT, MissionEvent.RESET): MissionState.INIT,
        # Pouso suave
        (MissionState.SOFT_LANDING, MissionEvent.TOUCHDOWN_CONFIRMED): MissionState.COMPLETED,
        (MissionState.SOFT_LANDING, MissionEvent.CRITICAL_FAILURE): MissionState.EMERGENCY_ABORT,
        # Fim da missão -> pronto para nova execução
        (MissionState.COMPLETED, MissionEvent.RESET): MissionState.INIT,
        (MissionState.COMPLETED, MissionEvent.START_MISSION): MissionState.TAKEOFF,
    }

    # Transições do superestado "Execução da missão"
    for exec_state in EXECUTION_STATES:
        table[(exec_state, MissionEvent.DETECTION_OR_ESTIMATE_LOST)] = MissionState.WAIT_RECOVERY
        table[(exec_state, MissionEvent.ALL_TARGETS_COMPLETE)] = MissionState.RETURN
        table[(exec_state, MissionEvent.OPERATOR_RETURN)] = MissionState.RETURN
        table[(exec_state, MissionEvent.OPERATOR_LAND)] = MissionState.SOFT_LANDING

    # Transições do superestado "Missão ativa"
    for active_state in ACTIVE_MISSION_STATES:
        table[(active_state, MissionEvent.CRITICAL_FAILURE)] = MissionState.EMERGENCY_ABORT
        table.setdefault((active_state, MissionEvent.OPERATOR_RETURN), MissionState.RETURN)
        table.setdefault((active_state, MissionEvent.OPERATOR_LAND), MissionState.SOFT_LANDING)

    return table


TRANSITION_TABLE: dict[tuple[MissionState, MissionEvent], MissionState] = _build_transition_table()


class StateMachine:
    """Máquina de estados determinística com controle de temporizadores e histórico."""

    def __init__(
        self,
        initial_state: MissionState = MissionState.INIT,
        clock: Optional[Callable[[], float]] = None,
        max_history: int = 200,
    ) -> None:
        self._clock = clock if clock is not None else time.monotonic
        self._state = initial_state
        now = self._clock()
        self._state_entered_at: float = now
        self._hold_started_at: Optional[float] = None
        self._hold_elapsed_s: float = 0.0
        self._hold_reset_count: int = 0
        self._mission_started_at: Optional[float] = None
        self._history: deque[StateTransitionRecord] = deque(maxlen=max_history)
        self._listeners: list[Callable[[StateTransitionRecord], None]] = []

    @property
    def state(self) -> MissionState:
        """Estado atual da máquina de estados."""
        return self._state

    @property
    def is_in_active_mission(self) -> bool:
        """Indica se está dentro do superestado `ACTIVE_MISSION`."""
        return self._state in ACTIVE_MISSION_STATES

    @property
    def is_in_execution(self) -> bool:
        """Indica se está dentro do superestado `EXECUTION` (Busca/Aprox/Hold/Afast)."""
        return self._state in EXECUTION_STATES

    @property
    def hold_reset_count(self) -> int:
        """Número de vezes em que a contagem contínua de `HOLD` foi reiniciada."""
        return self._hold_reset_count

    @property
    def history(self) -> tuple[StateTransitionRecord, ...]:
        """Histórico ordenado das últimas transições executadas."""
        return tuple(self._history)

    def add_listener(self, callback: Callable[[StateTransitionRecord], None]) -> None:
        """Registra observador chamado a cada transição válida."""
        self._listeners.append(callback)

    def state_elapsed_s(self, now: Optional[float] = None) -> float:
        """Tempo decorrido (s) desde a entrada no estado atual."""
        ref = self._clock() if now is None else float(now)
        return max(0.0, ref - self._state_entered_at)

    def mission_elapsed_s(self, now: Optional[float] = None) -> float:
        """Tempo total decorrido (s) desde o início da missão ativa."""
        if self._mission_started_at is None:
            return 0.0
        ref = self._clock() if now is None else float(now)
        return max(0.0, ref - self._mission_started_at)

    def get_hold_elapsed_s(self, now: Optional[float] = None) -> float:
        """Tempo contínuo acumulado no estado `HOLD` (0,0 fora de `HOLD`)."""
        if self._state is not MissionState.HOLD or self._hold_started_at is None:
            return 0.0
        ref = self._clock() if now is None else float(now)
        self._hold_elapsed_s = max(0.0, ref - self._hold_started_at)
        return self._hold_elapsed_s

    def reset_hold_timer(self, now: Optional[float] = None) -> None:
        """Zera a contagem de permanência contínua no estado `HOLD`."""
        ref = self._clock() if now is None else float(now)
        self._hold_started_at = ref if self._state is MissionState.HOLD else None
        self._hold_elapsed_s = 0.0
        self._hold_reset_count += 1

    def can_handle(self, event: MissionEvent) -> bool:
        """Verifica se existe transição válida para `(estado_atual, event)`."""
        return (self._state, event) in TRANSITION_TABLE

    def handle_event(
        self,
        event: MissionEvent,
        reason: str = "",
        now: Optional[float] = None,
    ) -> bool:
        """Aplica `event` segundo a tabela de transições; ignora e loga se inesperado."""
        key = (self._state, event)
        if key not in TRANSITION_TABLE:
            logger.warning(
                "Evento inesperado '%s' ignorado no estado '%s' (motivo=%s).",
                event.value,
                self._state.value,
                reason or "-",
            )
            return False

        ref = self._clock() if now is None else float(now)
        prev_state = self._state
        next_state = TRANSITION_TABLE[key]

        # Ações de saída do estado anterior
        if prev_state is MissionState.HOLD and next_state is not MissionState.HOLD:
            if event in (MissionEvent.LEFT_TOLERANCE, MissionEvent.DETECTION_OR_ESTIMATE_LOST):
                self._hold_reset_count += 1
            self._hold_started_at = None
            self._hold_elapsed_s = 0.0

        self._state = next_state
        self._state_entered_at = ref

        # Ações de entrada no novo estado
        if event is MissionEvent.START_MISSION:
            self._mission_started_at = ref
            self._hold_reset_count = 0
        elif next_state is MissionState.INIT:
            self._mission_started_at = None
            self._hold_started_at = None
            self._hold_elapsed_s = 0.0
        elif next_state is MissionState.HOLD:
            # Entry action obrigatória (Figura 3): zerar a contagem ao entrar em HOLD
            self._hold_started_at = ref
            self._hold_elapsed_s = 0.0

        record = StateTransitionRecord(
            from_state=prev_state,
            to_state=next_state,
            event=event,
            reason=reason,
            timestamp=time.time(),
        )
        self._history.append(record)
        logger.info(
            "FSM transição: %s --(%s)--> %s%s",
            prev_state.value,
            event.value,
            next_state.value,
            f" [{reason}]" if reason else "",
        )

        for listener in self._listeners:
            try:
                listener(record)
            except Exception:
                logger.exception("Erro em listener de transição da FSM.")

        return True
