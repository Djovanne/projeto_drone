"""Testes unitários do SafetySupervisor (Etapa 4)."""

from __future__ import annotations

from pathlib import Path

import pytest

from core.config_loader import ConfigLoader
from core.models import (
    ConnectionState,
    FailureReason,
    FlightState,
    SafetySeverity,
    Telemetry,
    VelocityCommand,
)
from safety.safety_supervisor import SafetySupervisor

PROJECT_ROOT = Path(__file__).resolve().parent.parent


def _load_safety_config():
    return ConfigLoader.load_system_config(PROJECT_ROOT / "config" / "system.yaml").safety


def _make_telemetry(
    *,
    x: float = 0.0,
    y: float = 0.0,
    z: float = 1.80,
    vx: float = 0.0,
    vy: float = 0.0,
    vz: float = 0.0,
    battery_pct: float = 90.0,
    position_valid: bool = True,
    timestamp: float = 100.0,
) -> Telemetry:
    return Telemetry(
        x=x,
        y=y,
        z=z,
        vx=vx,
        vy=vy,
        vz=vz,
        roll=0.0,
        pitch=0.0,
        yaw=0.0,
        battery_pct=battery_pct,
        flight_state=FlightState.FLYING,
        timestamp=timestamp,
        position_valid=position_valid,
    )


def test_safety_nominal_ok() -> None:
    sup = SafetySupervisor(_load_safety_config())
    status = sup.evaluate(_make_telemetry(), comm_healthy=True, now_wall_s=100.1)
    assert status.is_safe is True
    assert status.commands_allowed is True
    assert status.severity is SafetySeverity.OK
    assert status.violations == ()


def test_safety_blocks_commands_on_stale_or_invalid_telemetry() -> None:
    sup = SafetySupervisor(_load_safety_config())

    # Telemetria vencida (> 0,5 s)
    stale_status = sup.evaluate(_make_telemetry(timestamp=100.0), comm_healthy=True, now_wall_s=100.8)
    assert stale_status.is_safe is False
    assert stale_status.commands_allowed is False
    assert stale_status.requires_auto_land is True
    assert any(v.reason is FailureReason.TELEMETRY_STALE for v in stale_status.violations)

    # Posição inválida -> bloqueia comandos e gera WARNING para WAIT_RECOVERY
    inv_status = sup.evaluate(
        _make_telemetry(position_valid=False, timestamp=100.0),
        comm_healthy=True,
        now_wall_s=100.1,
    )
    assert inv_status.is_safe is True
    assert inv_status.commands_allowed is False
    assert inv_status.severity is SafetySeverity.WARNING
    assert any(v.reason is FailureReason.TELEMETRY_INVALID for v in inv_status.violations)


def test_safety_battery_volume_and_mission_timeout() -> None:
    sup = SafetySupervisor(_load_safety_config())

    # Bateria crítica <= 20% -> exige auto-pouso no lugar
    bat_status = sup.evaluate(_make_telemetry(battery_pct=19.5), comm_healthy=True, now_wall_s=100.1)
    assert bat_status.is_safe is False
    assert bat_status.requires_auto_land is True
    assert any(v.reason is FailureReason.BATTERY_CRITICAL for v in bat_status.violations)

    # Margem de obstáculo (R06): x=2.2 está dentro de 2.5 mas invade margem de 0.5 m
    margin_status = sup.evaluate(_make_telemetry(x=2.2), comm_healthy=True, now_wall_s=100.1)
    assert margin_status.severity is SafetySeverity.WARNING
    assert sup.obstacle_margin_events == 1
    assert any(v.reason is FailureReason.OBSTACLE_TOO_CLOSE for v in margin_status.violations)

    # Fora do volume seguro (x=2.6 > 2.5)
    oob_status = sup.evaluate(_make_telemetry(x=2.6), comm_healthy=True, now_wall_s=100.1)
    assert oob_status.is_safe is False
    assert sup.out_of_volume_events == 1
    assert any(v.reason is FailureReason.OUT_OF_SAFE_VOLUME for v in oob_status.violations)

    # Tempo máximo global de missão excedido (> 600 s)
    timeout_status = sup.evaluate(
        _make_telemetry(),
        comm_healthy=True,
        mission_elapsed_s=605.0,
        mission_active=True,
        now_wall_s=100.1,
    )
    assert timeout_status.is_safe is False
    assert any(v.reason is FailureReason.MISSION_TIMEOUT for v in timeout_status.violations)


def test_safety_comm_failure_callback_and_velocity_clamping() -> None:
    triggered: list[tuple[FailureReason, str, bool]] = []
    sup = SafetySupervisor(
        _load_safety_config(),
        on_critical_failure=lambda r, m, a: triggered.append((r, m, a)),
    )

    sup.notify_comm_failure("Watchdog disparado após 0.5 s")
    assert len(triggered) == 1
    assert triggered[0][0] is FailureReason.COMM_LOST
    assert triggered[0][2] is True

    status = sup.evaluate(
        _make_telemetry(),
        comm_healthy=True,
        connection_state=ConnectionState.TIMEOUT,
        now_wall_s=100.1,
    )
    assert status.is_safe is False
    assert status.commands_allowed is False

    # Limitação de velocidades em cruzeiro e aproximação final
    fast_cmd = VelocityCommand(vx=2.0, vy=0.0, vz=1.0, yaw_rate=2.0, timestamp=100.0)
    clamped_cruise = sup.clamp_velocity_command(fast_cmd, is_approach=False)
    assert clamped_cruise.horizontal_speed == pytest.approx(0.45)
    assert clamped_cruise.vz == pytest.approx(0.30)
    assert clamped_cruise.yaw_rate == pytest.approx(0.60)

    clamped_approach = sup.clamp_velocity_command(fast_cmd, is_approach=True)
    assert clamped_approach.horizontal_speed == pytest.approx(0.15)
    assert clamped_approach.vz == pytest.approx(0.15)


def test_safety_manual_override_and_virtual_stick_loss_blocks_commands() -> None:
    triggered: list[tuple[FailureReason, str, bool]] = []
    sup = SafetySupervisor(
        _load_safety_config(),
        on_critical_failure=lambda r, m, a: triggered.append((r, m, a)),
    )

    # 1) Telemetria com manual_override=True (Pause no RC-N2) -> falha crítica sem auto-pouso
    tel_override = Telemetry(
        x=0.0,
        y=0.0,
        z=1.80,
        vx=0.0,
        vy=0.0,
        vz=0.0,
        roll=0.0,
        pitch=0.0,
        yaw=0.0,
        battery_pct=88.0,
        flight_state=FlightState.EMERGENCY,
        timestamp=100.0,
        position_valid=True,
        manual_override=True,
        manual_override_reason="rc_pause_pressed",
        virtual_stick_enabled=False,
    )
    status = sup.evaluate(tel_override, comm_healthy=True, mission_active=True, now_wall_s=100.1)
    assert status.is_safe is False
    assert status.commands_allowed is False
    assert status.requires_auto_land is False
    assert any(v.reason is FailureReason.MANUAL_OVERRIDE for v in status.violations)

    # 2) Limpa trava e verifica perda de virtual_stick_enabled (True -> False) em voo ativo
    sup.clear_manual_override()
    tel_vs_on = Telemetry(
        x=0.5,
        y=0.0,
        z=1.80,
        vx=0.2,
        vy=0.0,
        vz=0.0,
        roll=0.0,
        pitch=0.0,
        yaw=0.0,
        battery_pct=88.0,
        flight_state=FlightState.FLYING,
        timestamp=101.0,
        position_valid=True,
        manual_override=False,
        virtual_stick_enabled=True,
    )
    ok_status = sup.evaluate(tel_vs_on, comm_healthy=True, mission_active=True, now_wall_s=101.05)
    assert ok_status.is_safe is True
    assert ok_status.commands_allowed is True

    tel_vs_off = Telemetry(
        x=0.5,
        y=0.0,
        z=1.80,
        vx=0.0,
        vy=0.0,
        vz=0.0,
        roll=0.0,
        pitch=0.0,
        yaw=0.0,
        battery_pct=88.0,
        flight_state=FlightState.HOVERING,
        timestamp=101.1,
        position_valid=True,
        manual_override=False,
        virtual_stick_enabled=False,
    )
    lost_status = sup.evaluate(tel_vs_off, comm_healthy=True, mission_active=True, now_wall_s=101.15)
    assert lost_status.is_safe is False
    assert lost_status.commands_allowed is False
    assert lost_status.requires_auto_land is False
    assert any(v.reason is FailureReason.MANUAL_OVERRIDE for v in lost_status.violations)

    # Callback imediato também sinaliza MANUAL_OVERRIDE com auto_land=False
    sup.notify_manual_override("rc_pause_pressed")
    assert len(triggered) == 1
    assert triggered[0][0] is FailureReason.MANUAL_OVERRIDE
    assert triggered[0][2] is False
