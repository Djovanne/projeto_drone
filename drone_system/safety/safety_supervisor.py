"""Supervisão contínua de segurança (`SafetySupervisor`) — Requisitos R06 e R07.

Monitora em cada ciclo:
- Saúde da comunicação PC <-> Android (incluindo alertas imediatos do watchdog).
- Presença, validade (`position_valid`) e atualidade (`telemetry_timeout_s`) da telemetria.
- Nível de bateria (alerta e nível crítico com pouso suave automático no lugar).
- Volume seguro da sala e margem mínima de afastamento de paredes/obstáculos (R06).
- Tempo máximo global da missão e limites de velocidade.

Bloqueia o envio de comandos de movimento sempre que os dados estiverem ausentes,
inválidos, desatualizados ou em condição crítica.
"""

from __future__ import annotations

import logging
import math
import threading
import time
from typing import Callable, Optional

from core.models import (
    ConnectionState,
    FailureReason,
    SafetyConfig,
    SafetySeverity,
    SafetyStatus,
    SafetyViolation,
    Telemetry,
    VelocityCommand,
)

logger = logging.getLogger(__name__)


class SafetySupervisor:
    """Supervisor central de restrições, geofence interno e tratamento de falhas."""

    def __init__(
        self,
        config: SafetyConfig,
        on_critical_failure: Optional[Callable[[FailureReason, str, bool], None]] = None,
    ) -> None:
        self._config = config
        self._lock = threading.RLock()
        self._on_critical_failure = on_critical_failure

        self._comm_failure_active = False
        self._comm_failure_reason = ""
        self._manual_override_active = False
        self._manual_override_reason = ""
        self._saw_virtual_stick_enabled = False
        self._out_of_volume_events = 0
        self._obstacle_margin_events = 0
        self._last_status: Optional[SafetyStatus] = None

    @property
    def config(self) -> SafetyConfig:
        """Configuração de segurança ativa."""
        return self._config

    @property
    def out_of_volume_events(self) -> int:
        """Contagem acumulada de violações do volume seguro da sala (R06)."""
        with self._lock:
            return self._out_of_volume_events

    @property
    def obstacle_margin_events(self) -> int:
        """Contagem acumulada de invasões da margem de obstáculo/parede (R06)."""
        with self._lock:
            return self._obstacle_margin_events

    @property
    def last_status(self) -> Optional[SafetyStatus]:
        """Último `SafetyStatus` avaliado."""
        with self._lock:
            return self._last_status

    def set_critical_failure_callback(
        self,
        callback: Optional[Callable[[FailureReason, str, bool], None]],
    ) -> None:
        """Define callback acionado imediatamente em eventos assíncronos críticos (ex.: watchdog)."""
        with self._lock:
            self._on_critical_failure = callback

    def notify_comm_failure(self, reason: str) -> None:
        """Recebe notificação imediata do watchdog TCP/Android e dispara falha `COMM_LOST`."""
        with self._lock:
            self._comm_failure_active = True
            self._comm_failure_reason = reason
            cb = self._on_critical_failure
            auto_land = self._config.auto_land_on_critical_failure

        logger.error("SafetySupervisor recebeu falha de comunicação imediata: %s", reason)
        if cb is not None:
            try:
                cb(FailureReason.COMM_LOST, reason, auto_land)
            except Exception:
                logger.exception("Erro ao notificar callback crítico do SafetySupervisor.")

    def clear_comm_failure(self) -> None:
        """Limpa o estado latched de falha de comunicação ao reconectar/reiniciar missão."""
        with self._lock:
            self._comm_failure_active = False
            self._comm_failure_reason = ""

    def notify_manual_override(self, reason: str = "rc_pause_pressed") -> None:
        """Recebe sinalização imediata de Pause/override físico no controle RC-N2."""
        with self._lock:
            self._manual_override_active = True
            self._manual_override_reason = reason
            cb = self._on_critical_failure

        msg = f"Override manual / Pause no RC-N2 detectado ({reason}); controle bloqueado."
        logger.error("SafetySupervisor recebeu override manual imediato: %s", msg)
        if cb is not None:
            try:
                # auto_land=False: piloto físico assumiu no RC-N2, o PC não deve disputar pouso
                cb(FailureReason.MANUAL_OVERRIDE, msg, False)
            except Exception:
                logger.exception("Erro ao notificar callback crítico de override manual.")

    def clear_manual_override(self) -> None:
        """Limpa o estado latched de override manual ao resetar explicitamente a missão."""
        with self._lock:
            self._manual_override_active = False
            self._manual_override_reason = ""
            self._saw_virtual_stick_enabled = False

    def evaluate(
        self,
        telemetry: Optional[Telemetry],
        *,
        comm_healthy: bool,
        connection_state: ConnectionState = ConnectionState.CONNECTED,
        mission_elapsed_s: float = 0.0,
        mission_active: bool = True,
        now_wall_s: Optional[float] = None,
    ) -> SafetyStatus:
        """Avalia todas as restrições de segurança e retorna um `SafetyStatus` imutável."""
        now = time.time() if now_wall_s is None else float(now_wall_s)
        violations: list[SafetyViolation] = []
        requires_auto_land = False
        commands_allowed = True

        with self._lock:
            comm_latched = self._comm_failure_active
            comm_reason = self._comm_failure_reason
            manual_latched = self._manual_override_active
            manual_reason = self._manual_override_reason
            saw_vs = self._saw_virtual_stick_enabled

        # 1. Comunicação / Watchdog
        if comm_latched or not comm_healthy or connection_state in (
            ConnectionState.DISCONNECTED,
            ConnectionState.TIMEOUT,
            ConnectionState.ERROR,
        ):
            msg = comm_reason or (
                f"Comunicação não saudável (estado={connection_state.value}, "
                f"healthy={comm_healthy})."
            )
            violations.append(
                SafetyViolation(
                    reason=FailureReason.COMM_LOST,
                    severity=SafetySeverity.CRITICAL,
                    message=msg,
                    timestamp=now,
                )
            )
            commands_allowed = False
            if self._config.auto_land_on_critical_failure:
                requires_auto_land = True

        # 1B. Override manual / botão Pause no RC-N2 ou perda de VirtualStick durante voo ativo
        vs_lost_in_flight = False
        if telemetry is not None and telemetry.virtual_stick_enabled is not None:
            if telemetry.virtual_stick_enabled:
                with self._lock:
                    self._saw_virtual_stick_enabled = True
                    saw_vs = True
            elif (
                mission_active
                and saw_vs
                and telemetry.flight_state.value in ("FLYING", "HOVERING")
            ):
                vs_lost_in_flight = True

        if manual_latched or (telemetry is not None and telemetry.manual_override) or vs_lost_in_flight:
            detail = (
                (telemetry.manual_override_reason if telemetry is not None and telemetry.manual_override_reason else "")
                or manual_reason
                or ("virtual_stick_disabled" if vs_lost_in_flight else "rc_pause_pressed")
            )
            with self._lock:
                self._manual_override_active = True
                self._manual_override_reason = detail
            violations.append(
                SafetyViolation(
                    reason=FailureReason.MANUAL_OVERRIDE,
                    severity=SafetySeverity.CRITICAL,
                    message=f"Override manual / Pause no RC-N2 detectado ({detail}); missão abortada.",
                    timestamp=now,
                )
            )
            commands_allowed = False
            requires_auto_land = False

        # 2. Presença, atualidade e validade da telemetria
        if telemetry is None:
            violations.append(
                SafetyViolation(
                    reason=FailureReason.TELEMETRY_STALE,
                    severity=SafetySeverity.CRITICAL if mission_active else SafetySeverity.WARNING,
                    message="Telemetria ausente.",
                    timestamp=now,
                )
            )
            commands_allowed = False
        else:
            age_s = telemetry.age_s(now)
            if age_s > self._config.telemetry_timeout_s:
                violations.append(
                    SafetyViolation(
                        reason=FailureReason.TELEMETRY_STALE,
                        severity=SafetySeverity.CRITICAL,
                        message=(
                            f"Telemetria desatualizada ({age_s:.3f} s > "
                            f"{self._config.telemetry_timeout_s:.2f} s)."
                        ),
                        timestamp=now,
                    )
                )
                commands_allowed = False
                if self._config.auto_land_on_critical_failure:
                    requires_auto_land = True

            if not telemetry.position_valid:
                # Posição visual inválida bloqueia comandos e sinaliza WARNING para WAIT_RECOVERY
                violations.append(
                    SafetyViolation(
                        reason=FailureReason.TELEMETRY_INVALID,
                        severity=SafetySeverity.WARNING,
                        message="Posição estimada da aeronave inválida (posicionamento visual).",
                        timestamp=now,
                    )
                )
                commands_allowed = False

            # 3. Bateria
            if telemetry.battery_pct <= self._config.min_battery_pct:
                violations.append(
                    SafetyViolation(
                        reason=FailureReason.BATTERY_CRITICAL,
                        severity=SafetySeverity.CRITICAL,
                        message=(
                            f"Bateria crítica: {telemetry.battery_pct:.1f}% "
                            f"(<= {self._config.min_battery_pct:.1f}%)."
                        ),
                        timestamp=now,
                    )
                )
                commands_allowed = False
                if self._config.auto_land_on_critical_failure:
                    requires_auto_land = True
            elif telemetry.battery_pct <= self._config.warning_battery_pct:
                violations.append(
                    SafetyViolation(
                        reason=FailureReason.BATTERY_CRITICAL,
                        severity=SafetySeverity.WARNING,
                        message=(
                            f"Alerta de bateria baixa: {telemetry.battery_pct:.1f}% "
                            f"(<= {self._config.warning_battery_pct:.1f}%)."
                        ),
                        timestamp=now,
                    )
                )

            # 4. Volume seguro da sala e margem de obstáculos (R06)
            vol = self._config.safe_volume
            out_of_bounds = (
                telemetry.x < vol.x_min_m
                or telemetry.x > vol.x_max_m
                or telemetry.y < vol.y_min_m
                or telemetry.y > vol.y_max_m
                or telemetry.z < (vol.z_min_m - 0.05)
                or telemetry.z > vol.z_max_m
            )
            if out_of_bounds:
                with self._lock:
                    self._out_of_volume_events += 1
                violations.append(
                    SafetyViolation(
                        reason=FailureReason.OUT_OF_SAFE_VOLUME,
                        severity=SafetySeverity.CRITICAL,
                        message=(
                            f"Drone fora do volume seguro: "
                            f"({telemetry.x:.2f}, {telemetry.y:.2f}, {telemetry.z:.2f}) m."
                        ),
                        timestamp=now,
                    )
                )
                commands_allowed = False
            elif vol.obstacle_margin_m > 0.0:
                margin = vol.obstacle_margin_m
                near_wall = (
                    telemetry.x < vol.x_min_m + margin
                    or telemetry.x > vol.x_max_m - margin
                    or telemetry.y < vol.y_min_m + margin
                    or telemetry.y > vol.y_max_m - margin
                )
                if near_wall:
                    with self._lock:
                        self._obstacle_margin_events += 1
                    violations.append(
                        SafetyViolation(
                            reason=FailureReason.OBSTACLE_TOO_CLOSE,
                            severity=SafetySeverity.WARNING,
                            message=(
                                f"Invasão da margem de obstáculo ({margin:.2f} m): "
                                f"({telemetry.x:.2f}, {telemetry.y:.2f}) m."
                            ),
                            timestamp=now,
                        )
                    )

            # 5. Limites de velocidade medidos (com margem de 25% contra ruído de sensor)
            if telemetry.horizontal_speed > (self._config.max_vxy_mps * 1.25 + 0.05):
                violations.append(
                    SafetyViolation(
                        reason=FailureReason.SPEED_LIMIT_EXCEEDED,
                        severity=SafetySeverity.WARNING,
                        message=(
                            f"Velocidade horizontal acima do limite: "
                            f"{telemetry.horizontal_speed:.2f} m/s "
                            f"(máx {self._config.max_vxy_mps:.2f} m/s)."
                        ),
                        timestamp=now,
                    )
                )

        # 6. Tempo máximo global de missão
        if mission_active and mission_elapsed_s > self._config.max_mission_time_s:
            violations.append(
                SafetyViolation(
                    reason=FailureReason.MISSION_TIMEOUT,
                    severity=SafetySeverity.CRITICAL,
                    message=(
                        f"Tempo máximo de missão excedido: {mission_elapsed_s:.1f} s "
                        f"(> {self._config.max_mission_time_s:.1f} s)."
                    ),
                    timestamp=now,
                )
            )
            commands_allowed = False

        # Consolida severidade global
        if any(v.severity is SafetySeverity.CRITICAL for v in violations):
            overall = SafetySeverity.CRITICAL
        elif any(v.severity is SafetySeverity.WARNING for v in violations):
            overall = SafetySeverity.WARNING
        else:
            overall = SafetySeverity.OK

        status = SafetyStatus(
            is_safe=(overall is not SafetySeverity.CRITICAL),
            commands_allowed=commands_allowed and (overall is not SafetySeverity.CRITICAL),
            severity=overall,
            violations=tuple(violations),
            requires_auto_land=requires_auto_land,
            timestamp=now,
        )
        with self._lock:
            self._last_status = status
        return status

    def clamp_velocity_command(
        self,
        cmd: VelocityCommand,
        *,
        is_approach: bool = False,
    ) -> VelocityCommand:
        """Limita um `VelocityCommand` aos tetos de segurança (cruzeiro ou aproximação)."""
        max_vxy = (
            self._config.approach_max_vxy_mps if is_approach else self._config.max_vxy_mps
        )
        max_vz = (
            self._config.approach_max_vz_mps if is_approach else self._config.max_vz_mps
        )
        max_yaw = self._config.max_yaw_rate_radps

        vx, vy = cmd.vx, cmd.vy
        horiz = math.hypot(vx, vy)
        if horiz > max_vxy and horiz > 1e-9:
            scale = max_vxy / horiz
            vx *= scale
            vy *= scale

        vz = max(-max_vz, min(max_vz, cmd.vz))
        yaw_rate = max(-max_yaw, min(max_yaw, cmd.yaw_rate))

        return VelocityCommand(
            vx=vx,
            vy=vy,
            vz=vz,
            yaw_rate=yaw_rate,
            timestamp=cmd.timestamp,
        )
