"""Gerenciador central de missões (`MissionManager`).

Orquestra de forma desacoplada do hardware:
- Máquina de estados explícita (`StateMachine`).
- Estratégia da missão ativa (`SquareFlightMission` ou `BalloonSearchMission`).
- Supervisão contínua de segurança (`SafetySupervisor`) ligada diretamente ao
  watchdog de comunicação do `AndroidBridgeAdapter`.
- Pipeline opcional de percepção (`perception_provider`), passando
  `perception_data: Optional[PerceptionResult] = None` à estratégia ativa.
- Registro não bloqueante de telemetria e eventos (`TelemetryLogger`).
"""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass
import logging
import threading
import time
from typing import Any, Callable, Optional

from core.models import (
    AppConfig,
    CameraFrame,
    ConnectionState,
    FailureReason,
    FlightState,
    PerceptionResult,
    SafetySeverity,
    SafetyStatus,
    Telemetry,
    VelocityCommand,
)
from drone.interface import DroneInterface
from logging_system.telemetry_logger import TelemetryLogger
from missions.base import MissionStrategy, StrategyAction, create_mission_strategy
from safety.safety_supervisor import SafetySupervisor
from states.events import MissionEvent, MissionState, StateTransitionRecord
from states.state_machine import StateMachine

logger = logging.getLogger(__name__)

PerceptionProvider = Callable[[CameraFrame, Telemetry], Optional[PerceptionResult]]


@dataclass(frozen=True)
class MissionSnapshot:
    """Instantâneo thread-safe do estado do sistema para exibição na GUI ou testes."""

    timestamp: float
    state: MissionState
    connection_state: ConnectionState
    mission_name: str
    mission_elapsed_s: float
    hold_elapsed_s: float
    hold_target_s: float
    telemetry: Optional[Telemetry]
    latest_frame: Optional[CameraFrame]
    perception: Optional[PerceptionResult]
    safety_status: Optional[SafetyStatus]
    last_command: Optional[VelocityCommand]
    target_name: str
    target_color: str
    distance_est_m: Optional[float]
    distance_unc_m: Optional[float]
    progress_summary: dict[str, Any]
    recent_events: tuple[str, ...]
    last_failure_reason: Optional[FailureReason] = None


class MissionManager:
    """Orquestrador central da malha de 10 Hz independente de hardware."""

    def __init__(
        self,
        config: AppConfig,
        drone: DroneInterface,
        safety_supervisor: SafetySupervisor,
        telemetry_logger: Optional[TelemetryLogger] = None,
        strategy: Optional[MissionStrategy] = None,
        perception_provider: Optional[PerceptionProvider] = None,
        clock: Optional[Callable[[], float]] = None,
    ) -> None:
        self._config = config
        self._drone = drone
        self._safety = safety_supervisor
        self._logger = telemetry_logger
        self._strategy = strategy or create_mission_strategy(
            config.mission, safety_config=config.system.safety
        )
        self._perception_provider = perception_provider
        self._clock = clock if clock is not None else time.monotonic

        self._lock = threading.RLock()
        self._fsm = StateMachine(initial_state=MissionState.INIT, clock=self._clock)
        self._fsm.add_listener(self._on_state_transition)

        self._loop_stop_event = threading.Event()
        self._loop_thread: Optional[threading.Thread] = None

        self._takeoff_command_sent = False
        self._landing_command_sent = False
        self._pending_auto_land = False
        self._last_failure_reason: Optional[FailureReason] = None
        self._last_action = StrategyAction()
        self._last_command: Optional[VelocityCommand] = None
        self._last_perception: Optional[PerceptionResult] = None
        self._last_frame: Optional[CameraFrame] = None
        self._last_telemetry: Optional[Telemetry] = None
        self._last_safety_status: Optional[SafetyStatus] = None
        self._recent_events: deque[str] = deque(maxlen=50)

        # Liga watchdog de comunicação e override manual diretamente ao SafetySupervisor -> MissionManager
        self._safety.set_critical_failure_callback(self._on_safety_critical_failure)
        self._drone.set_watchdog_callback(self._safety.notify_comm_failure)
        if hasattr(self._drone, "set_manual_override_callback"):
            self._drone.set_manual_override_callback(self._safety.notify_manual_override)

    # ------------------------------------------------------------------
    # Propriedades de leitura
    # ------------------------------------------------------------------

    @property
    def state(self) -> MissionState:
        with self._lock:
            return self._fsm.state

    @property
    def state_machine(self) -> StateMachine:
        return self._fsm

    @property
    def strategy(self) -> MissionStrategy:
        return self._strategy

    @property
    def safety_supervisor(self) -> SafetySupervisor:
        return self._safety

    @property
    def last_failure_reason(self) -> Optional[FailureReason]:
        with self._lock:
            return self._last_failure_reason

    def set_perception_provider(self, provider: Optional[PerceptionProvider]) -> None:
        """Permite acoplar/desacoplar dinamicamente o módulo de percepção (Etapa 5)."""
        with self._lock:
            self._perception_provider = provider

    # ------------------------------------------------------------------
    # Comandos do operador (GUI / CLI)
    # ------------------------------------------------------------------

    def start_mission(self, now_s: Optional[float] = None) -> bool:
        """Inicia a missão a partir de `INIT` ou `COMPLETED` se o drone estiver saudável."""
        with self._lock:
            if not self._drone.is_connected() or not self._drone.is_communication_healthy():
                self._record_event(
                    "START_REJECTED",
                    "Início negado: drone desconectado ou comunicação instável.",
                    severity="WARNING",
                )
                return False

            latest_tel = self._drone.get_telemetry()
            if latest_tel is not None and latest_tel.manual_override:
                self._record_event(
                    "START_REJECTED",
                    "Início negado: trava de Pause/override físico no RC-N2 ativa no app Android (rearme primeiro).",
                    severity="WARNING",
                )
                return False

            self._safety.clear_comm_failure()
            self._safety.clear_manual_override()
            if hasattr(self._drone, "clear_manual_override"):
                self._drone.clear_manual_override()
            self._strategy.reset()
            self._takeoff_command_sent = False
            self._landing_command_sent = False
            self._pending_auto_land = False
            self._last_failure_reason = None

            if not self._fsm.handle_event(
                MissionEvent.START_MISSION,
                reason=f"Operador iniciou '{self._strategy.name}'",
                now=now_s,
            ):
                return False

            if self._logger is not None:
                self._logger.start()
            self._record_event(
                "MISSION_STARTED",
                f"Missão iniciada: {self._strategy.name}",
                severity="INFO",
            )
            return True

    def emergency_abort(
        self,
        reason: str = "operator_abort",
        *,
        failure_reason: FailureReason = FailureReason.OPERATOR_ABORT,
        auto_land: bool = False,
        now_s: Optional[float] = None,
    ) -> None:
        """Parada imediata de 1 clique: `emergency_hover()`, encerra missão e vai para `EMERGENCY_ABORT`."""
        with self._lock:
            # Em override manual/Pause no RC-N2, o piloto físico já assumiu: não enviar comandos ao drone
            if failure_reason is not FailureReason.MANUAL_OVERRIDE:
                self._drone.emergency_hover(reason=reason)
            self._last_command = VelocityCommand.zero()
            self._last_failure_reason = failure_reason
            self._pending_auto_land = False if failure_reason is FailureReason.MANUAL_OVERRIDE else bool(auto_land)
            self._landing_command_sent = False

            if self._fsm.state is not MissionState.EMERGENCY_ABORT:
                if self._fsm.can_handle(MissionEvent.CRITICAL_FAILURE):
                    self._fsm.handle_event(
                        MissionEvent.CRITICAL_FAILURE,
                        reason=f"{failure_reason.value}: {reason}",
                        now=now_s,
                    )

            self._record_event(
                "EMERGENCY_ABORT",
                f"Abortar acionado ({failure_reason.value}): {reason}",
                severity="CRITICAL",
                details={"failure_reason": failure_reason.value, "auto_land": auto_land},
            )

    def request_return(self, now_s: Optional[float] = None) -> bool:
        """Solicita retorno controlado ao ponto inicial (permitido em voo ou após abort manual)."""
        with self._lock:
            if not self._drone.is_communication_healthy():
                self._record_event(
                    "RETURN_REJECTED",
                    "Retorno negado: comunicação indisponível.",
                    severity="WARNING",
                )
                return False
            self._pending_auto_land = False
            ok = self._fsm.handle_event(
                MissionEvent.OPERATOR_RETURN,
                reason="Retorno solicitado pelo operador",
                now=now_s,
            )
            if ok:
                self._record_event("OPERATOR_RETURN", "Operador comandou Retorno.", severity="INFO")
            return ok

    def request_soft_landing(self, now_s: Optional[float] = None) -> bool:
        """Solicita pouso suave controlado no local atual."""
        with self._lock:
            self._pending_auto_land = False
            ok = self._fsm.handle_event(
                MissionEvent.OPERATOR_LAND,
                reason="Pouso suave solicitado pelo operador",
                now=now_s,
            )
            if ok:
                self._landing_command_sent = False
                self._record_event(
                    "OPERATOR_LAND",
                    "Operador comandou Pouso Suave.",
                    severity="INFO",
                )
            return ok

    def reset_mission(self, now_s: Optional[float] = None) -> bool:
        """Retorna a máquina de estados para `INIT` após encerramento seguro."""
        with self._lock:
            self._strategy.reset()
            self._safety.clear_comm_failure()
            self._safety.clear_manual_override()
            if hasattr(self._drone, "clear_manual_override"):
                self._drone.clear_manual_override()
            self._takeoff_command_sent = False
            self._landing_command_sent = False
            self._pending_auto_land = False
            self._last_failure_reason = None
            return self._fsm.handle_event(
                MissionEvent.RESET,
                reason="Reinicialização para INIT",
                now=now_s,
            )

    # ------------------------------------------------------------------
    # Loop de controle (10 Hz) e passo único determinístico
    # ------------------------------------------------------------------

    def start_loop(self) -> None:
        """Inicia thread dedicada executando `step()` na frequência `system.loop_hz` (10 Hz)."""
        with self._lock:
            if self._loop_thread is not None and self._loop_thread.is_alive():
                return
            self._loop_stop_event.clear()
            self._loop_thread = threading.Thread(
                target=self._control_loop,
                name="MissionManager-Loop",
                daemon=True,
            )
            self._loop_thread.start()

    def stop_loop(self) -> None:
        """Encerra a thread da malha de controle com segurança."""
        self._loop_stop_event.set()
        if (
            self._loop_thread is not None
            and self._loop_thread.is_alive()
            and self._loop_thread is not threading.current_thread()
        ):
            self._loop_thread.join(timeout=2.0)

    def _control_loop(self) -> None:
        period = 1.0 / max(1.0, self._config.system.loop_hz)
        while not self._loop_stop_event.is_set():
            cycle_start = time.monotonic()
            try:
                self.step()
            except Exception as exc:
                logger.exception("Exceção não tratada na malha do MissionManager.")
                self.emergency_abort(
                    reason=f"internal_error: {exc}",
                    failure_reason=FailureReason.INTERNAL_ERROR,
                    auto_land=self._config.system.safety.auto_land_on_critical_failure,
                )
            elapsed = time.monotonic() - cycle_start
            wait_s = max(0.0, period - elapsed)
            self._loop_stop_event.wait(wait_s)

    def step(
        self,
        now_mono_s: Optional[float] = None,
        now_wall_s: Optional[float] = None,
    ) -> MissionSnapshot:
        """Executa exatamente um ciclo da malha de supervisão, percepção, FSM e controle."""
        with self._lock:
            mono_now = self._clock() if now_mono_s is None else float(now_mono_s)
            wall_now = time.time() if now_wall_s is None else float(now_wall_s)

            telemetry = self._drone.get_telemetry()
            frame = self._drone.get_latest_frame()
            comm_healthy = self._drone.is_communication_healthy()
            conn_state = self._drone.get_connection_state()

            self._last_telemetry = telemetry
            self._last_frame = frame

            mission_active = self._fsm.is_in_active_mission or self._fsm.state is MissionState.RETURN
            mission_elapsed = self._fsm.mission_elapsed_s(mono_now)

            # 1. Avaliação contínua de segurança
            safety_status = self._safety.evaluate(
                telemetry,
                comm_healthy=comm_healthy,
                connection_state=conn_state,
                mission_elapsed_s=mission_elapsed,
                mission_active=mission_active,
                now_wall_s=wall_now,
            )
            self._last_safety_status = safety_status

            cycle_event_label = ""
            cmd_sent: Optional[VelocityCommand] = None
            action = StrategyAction()

            # 2. Falha crítica durante missão ativa ou retorno -> EMERGENCY_ABORT imediato
            if not safety_status.is_safe and (
                self._fsm.is_in_active_mission or self._fsm.state is MissionState.RETURN
            ):
                primary = next(
                    (v for v in safety_status.violations if v.severity is SafetySeverity.CRITICAL),
                    None,
                )
                reason_enum = primary.reason if primary is not None else FailureReason.INTERNAL_ERROR
                msg = primary.message if primary is not None else "Violação crítica de segurança."
                self.emergency_abort(
                    reason=msg,
                    failure_reason=reason_enum,
                    auto_land=safety_status.requires_auto_land,
                    now_s=mono_now,
                )
                cycle_event_label = f"CRITICAL:{reason_enum.value}"

            # 3. Execução conforme estado atual da FSM
            current_state = self._fsm.state

            if current_state is MissionState.EMERGENCY_ABORT:
                # Garante hover seguro; se marcado para auto-pouso (bateria/comm) e conectado, pousa no lugar
                if self._pending_auto_land and self._drone.is_connected():
                    self._pending_auto_land = False
                    if self._fsm.handle_event(
                        MissionEvent.AUTO_EMERGENCY_LAND,
                        reason="Pouso suave automático no lugar após falha crítica",
                        now=mono_now,
                    ):
                        self._landing_command_sent = False
                        cycle_event_label = "AUTO_EMERGENCY_LAND"
                        current_state = self._fsm.state

            if current_state is MissionState.SOFT_LANDING:
                if not self._landing_command_sent and self._drone.is_connected():
                    max_vz = min(
                        self._strategy.get_soft_landing_max_vz_mps(),
                        self._config.system.safety.soft_landing_max_vz_mps,
                    )
                    self._drone.land(max_vz_mps=max_vz)
                    self._landing_command_sent = True
                    cycle_event_label = cycle_event_label or "LAND_COMMAND_SENT"

                if telemetry is not None and (
                    telemetry.flight_state is FlightState.LANDED
                    or (
                        telemetry.altitude_m <= 0.05
                        and telemetry.vertical_speed <= 0.05
                        and self._fsm.state_elapsed_s(mono_now) >= 0.5
                    )
                ):
                    if self._fsm.handle_event(
                        MissionEvent.TOUCHDOWN_CONFIRMED,
                        reason=f"Toque confirmado (vz={telemetry.vertical_speed:.2f} m/s)",
                        now=mono_now,
                    ):
                        cycle_event_label = "TOUCHDOWN_CONFIRMED"

            elif current_state is MissionState.TAKEOFF:
                if not self._takeoff_command_sent:
                    if safety_status.commands_allowed:
                        self._drone.takeoff(
                            target_altitude_m=self._strategy.get_takeoff_altitude_m()
                        )
                        self._takeoff_command_sent = True
                        cycle_event_label = "TAKEOFF_COMMAND_SENT"
                if telemetry is not None:
                    action = self._strategy.compute_step(
                        state=current_state,
                        telemetry=telemetry,
                        hold_elapsed_s=0.0,
                        state_elapsed_s=self._fsm.state_elapsed_s(mono_now),
                        perception_data=None,
                    )
                    if action.event is not None:
                        if self._fsm.handle_event(action.event, reason=action.note, now=mono_now):
                            cycle_event_label = action.event.value

            elif self._fsm.is_in_execution or current_state in (
                MissionState.WAIT_RECOVERY,
                MissionState.RETURN,
            ):
                # Executa percepção opcional se provedor estiver conectado
                perception_data: Optional[PerceptionResult] = None
                if (
                    self._perception_provider is not None
                    and frame is not None
                    and telemetry is not None
                ):
                    try:
                        perception_data = self._perception_provider(frame, telemetry)
                    except Exception:
                        logger.exception("Falha no provedor de percepção; seguindo sem detecção.")
                        perception_data = None
                self._last_perception = perception_data

                if telemetry is not None:
                    hold_elapsed = self._fsm.get_hold_elapsed_s(mono_now)
                    state_elapsed = self._fsm.state_elapsed_s(mono_now)
                    action = self._strategy.compute_step(
                        state=current_state,
                        telemetry=telemetry,
                        hold_elapsed_s=hold_elapsed,
                        state_elapsed_s=state_elapsed,
                        perception_data=perception_data,
                    )

                    if action.event is not None:
                        if self._fsm.handle_event(action.event, reason=action.note, now=mono_now):
                            cycle_event_label = action.event.value

                    # Envio de comando de movimento respeitando bloqueio do SafetySupervisor
                    if safety_status.commands_allowed and action.velocity_command is not None:
                        clamped = self._safety.clamp_velocity_command(
                            action.velocity_command,
                            is_approach=action.is_approach_phase,
                        )
                        if self._drone.send_velocity_command(
                            clamped.vx,
                            clamped.vy,
                            clamped.vz,
                            clamped.yaw_rate,
                        ):
                            cmd_sent = clamped
                    elif not safety_status.commands_allowed and self._drone.is_connected():
                        # Bloqueio seguro: mantém pairado sem avançar
                        self._drone.send_velocity_command(0.0, 0.0, 0.0, 0.0)
                        cmd_sent = VelocityCommand.zero(wall_now)

            self._last_action = action
            if cmd_sent is not None:
                self._last_command = cmd_sent

            # 4. Registro não bloqueante de telemetria em CSV
            hold_for_log = self._fsm.get_hold_elapsed_s(mono_now)
            if self._logger is not None:
                self._logger.log_cycle(
                    timestamp=wall_now,
                    mission_elapsed_s=self._fsm.mission_elapsed_s(mono_now),
                    state=self._fsm.state.value,
                    connection_state=conn_state,
                    telemetry=telemetry,
                    command=cmd_sent,
                    target_name=action.target_name,
                    target_color=action.target_color,
                    distance_est_m=action.distance_est_m,
                    distance_unc_m=action.distance_unc_m,
                    distance_method=action.distance_method,
                    hold_elapsed_s=hold_for_log,
                    safety_status=safety_status,
                    event=cycle_event_label,
                )

            return self._build_snapshot_locked(mono_now, wall_now)

    def get_snapshot(self) -> MissionSnapshot:
        """Retorna um instantâneo thread-safe do estado atual da aplicação."""
        with self._lock:
            return self._build_snapshot_locked(self._clock(), time.time())

    # ------------------------------------------------------------------
    # Callbacks internos (Watchdog / Safety / FSM)
    # ------------------------------------------------------------------

    def _on_safety_critical_failure(
        self,
        reason_enum: FailureReason,
        message: str,
        auto_land: bool,
    ) -> None:
        """Callback imediato disparado pelo SafetySupervisor (ex.: watchdog COMM_LOST)."""
        with self._lock:
            # Só aciona abort imediato se houver missão/retorno em andamento ou voo ativo
            in_flight_state = (
                self._fsm.is_in_active_mission
                or self._fsm.state in (MissionState.RETURN, MissionState.SOFT_LANDING)
            )
            if in_flight_state:
                self.emergency_abort(
                    reason=message,
                    failure_reason=reason_enum,
                    auto_land=auto_land,
                )
            else:
                self._last_failure_reason = reason_enum
                self._record_event(
                    f"SAFETY_{reason_enum.value.upper()}",
                    message,
                    severity="CRITICAL",
                )

    def _on_state_transition(self, record: StateTransitionRecord) -> None:
        msg = f"{record.from_state.value} --({record.event.value})--> {record.to_state.value}"
        if record.reason:
            msg = f"{msg} [{record.reason}]"
        self._record_event(
            "STATE_TRANSITION",
            msg,
            severity="INFO",
            details={
                "from_state": record.from_state.value,
                "to_state": record.to_state.value,
                "event": record.event.value,
                "reason": record.reason,
            },
        )

    def _record_event(
        self,
        event_type: str,
        message: str,
        *,
        severity: str = "INFO",
        details: Optional[dict[str, Any]] = None,
    ) -> None:
        stamp = time.strftime("%H:%M:%S")
        self._recent_events.append(f"[{stamp}] [{severity}] {message}")
        if self._logger is not None:
            self._logger.log_event(
                event_type=event_type,
                message=message,
                state=self._fsm.state.value,
                severity=severity,
                details=details,
            )

    def _build_snapshot_locked(self, mono_now: float, wall_now: float) -> MissionSnapshot:
        return MissionSnapshot(
            timestamp=wall_now,
            state=self._fsm.state,
            connection_state=self._drone.get_connection_state(),
            mission_name=self._strategy.name,
            mission_elapsed_s=self._fsm.mission_elapsed_s(mono_now),
            hold_elapsed_s=self._fsm.get_hold_elapsed_s(mono_now),
            hold_target_s=self._strategy.get_hold_duration_s(),
            telemetry=self._last_telemetry,
            latest_frame=self._last_frame,
            perception=self._last_perception,
            safety_status=self._last_safety_status,
            last_command=self._last_command,
            target_name=self._last_action.target_name,
            target_color=self._last_action.target_color,
            distance_est_m=self._last_action.distance_est_m,
            distance_unc_m=self._last_action.distance_unc_m,
            progress_summary=self._strategy.get_progress_summary(),
            recent_events=tuple(self._recent_events),
            last_failure_reason=self._last_failure_reason,
        )
