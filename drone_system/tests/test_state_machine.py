"""Testes unitários da máquina de estados explícita (Etapa 4)."""

from __future__ import annotations

import pytest

from states.events import MissionEvent, MissionState
from states.state_machine import StateMachine


def test_full_nominal_state_machine_lifecycle() -> None:
    now = [0.0]
    fsm = StateMachine(clock=lambda: now[0])

    assert fsm.state is MissionState.INIT
    assert fsm.handle_event(MissionEvent.START_MISSION) is True
    assert fsm.state is MissionState.TAKEOFF
    assert fsm.is_in_active_mission is True

    now[0] = 5.0
    assert fsm.handle_event(MissionEvent.TAKEOFF_COMPLETE) is True
    assert fsm.state is MissionState.SEARCH_OR_MOVE
    assert fsm.is_in_execution is True

    now[0] = 10.0
    assert fsm.handle_event(MissionEvent.TARGET_SELECTED) is True
    assert fsm.state is MissionState.APPROACH

    now[0] = 15.0
    assert fsm.handle_event(MissionEvent.ENTERED_TOLERANCE) is True
    assert fsm.state is MissionState.HOLD
    assert fsm.get_hold_elapsed_s() == pytest.approx(0.0)

    # Avança 30 s e sai da tolerância -> deve voltar a APPROACH e zerar contagem de 60 s
    now[0] = 45.0
    assert fsm.get_hold_elapsed_s() == pytest.approx(30.0)
    assert fsm.handle_event(MissionEvent.LEFT_TOLERANCE) is True
    assert fsm.state is MissionState.APPROACH
    assert fsm.get_hold_elapsed_s() == pytest.approx(0.0)
    assert fsm.hold_reset_count == 1

    # Reentra em HOLD e permanece 60 s contínuos
    now[0] = 50.0
    assert fsm.handle_event(MissionEvent.ENTERED_TOLERANCE) is True
    now[0] = 110.0
    assert fsm.get_hold_elapsed_s() == pytest.approx(60.0)
    assert fsm.handle_event(MissionEvent.HOLD_COMPLETE) is True
    assert fsm.state is MissionState.RETREAT

    now[0] = 115.0
    assert fsm.handle_event(MissionEvent.RETREAT_COMPLETE) is True
    assert fsm.state is MissionState.SEARCH_OR_MOVE

    now[0] = 120.0
    assert fsm.handle_event(MissionEvent.ALL_TARGETS_COMPLETE) is True
    assert fsm.state is MissionState.RETURN

    now[0] = 130.0
    assert fsm.handle_event(MissionEvent.RETURN_COMPLETE) is True
    assert fsm.state is MissionState.SOFT_LANDING

    now[0] = 138.0
    assert fsm.handle_event(MissionEvent.TOUCHDOWN_CONFIRMED) is True
    assert fsm.state is MissionState.COMPLETED

    assert fsm.handle_event(MissionEvent.RESET) is True
    assert fsm.state is MissionState.INIT


def test_wait_recovery_and_unexpected_events() -> None:
    now = [0.0]
    fsm = StateMachine(clock=lambda: now[0])

    # Evento inesperado em INIT é ignorado sem alterar estado
    assert fsm.handle_event(MissionEvent.HOLD_COMPLETE) is False
    assert fsm.state is MissionState.INIT

    fsm.handle_event(MissionEvent.START_MISSION)
    fsm.handle_event(MissionEvent.TAKEOFF_COMPLETE)
    fsm.handle_event(MissionEvent.TARGET_SELECTED)
    fsm.handle_event(MissionEvent.ENTERED_TOLERANCE)

    # Perda de detecção durante HOLD -> WAIT_RECOVERY e incrementa contador de reinício
    now[0] = 20.0
    assert fsm.handle_event(MissionEvent.DETECTION_OR_ESTIMATE_LOST) is True
    assert fsm.state is MissionState.WAIT_RECOVERY
    assert fsm.hold_reset_count == 1
    assert fsm.get_hold_elapsed_s() == pytest.approx(0.0)

    # Timeout de recuperação -> volta a SEARCH_OR_MOVE
    now[0] = 25.0
    assert fsm.handle_event(MissionEvent.RECOVERY_TIMEOUT) is True
    assert fsm.state is MissionState.SEARCH_OR_MOVE


def test_critical_failure_and_recovery_options() -> None:
    fsm = StateMachine()
    fsm.handle_event(MissionEvent.START_MISSION)
    fsm.handle_event(MissionEvent.TAKEOFF_COMPLETE)

    assert fsm.handle_event(MissionEvent.CRITICAL_FAILURE, reason="operator_abort") is True
    assert fsm.state is MissionState.EMERGENCY_ABORT

    # Após abort manual, operador pode escolher retorno controlado ou pouso suave
    assert fsm.can_handle(MissionEvent.OPERATOR_RETURN) is True
    assert fsm.can_handle(MissionEvent.OPERATOR_LAND) is True
    assert fsm.can_handle(MissionEvent.AUTO_EMERGENCY_LAND) is True

    assert fsm.handle_event(MissionEvent.AUTO_EMERGENCY_LAND) is True
    assert fsm.state is MissionState.SOFT_LANDING
