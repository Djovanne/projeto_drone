"""Estratégia do Projeto 1 — Voo Quadrado de Familiarização (P01–P06, T01).

Sequência configurada:
  A=(0; 0; 1,80) -> B=(1,50; 0; 1,80) -> C=(1,50; 1,50; 1,80) -> D=(0; 1,50; 1,80)
  -> retorno a A (sem segunda espera de 60 s antes do pouso suave).

Em cada vértice, exige 60 s contínuos dentro de todos os critérios T01:
- Altura: 1,80 m ± 0,10 m
- Posição horizontal: ± 0,30 m
- Voo pairado: v_xy <= 0,20 m/s e v_z <= 0,10 m/s
Se sair de qualquer critério durante `HOLD`, emite `LEFT_TOLERANCE` e reinicia os 60 s.
"""

from __future__ import annotations

import logging
import math
from typing import Any, Optional

from control.motion_controllers import PositionController, VelocityLimiter
from core.models import (
    PerceptionResult,
    SquareMissionConfig,
    Telemetry,
    Vector3D,
    VelocityCommand,
    Waypoint,
)
from missions.base import MissionStrategy, StrategyAction
from states.events import EXECUTION_STATES, MissionEvent, MissionState

logger = logging.getLogger(__name__)


class SquareFlightMission(MissionStrategy):
    """Implementação da estratégia do Projeto 1 sobre a máquina de estados compartilhada."""

    def __init__(
        self,
        config: SquareMissionConfig,
        velocity_limiter: Optional[VelocityLimiter] = None,
    ) -> None:
        self._config = config
        self._controller = PositionController(config.control, limiter=velocity_limiter)
        self._current_index: int = 0
        self._completed_waypoints: list[str] = []
        self._retreat_target: Optional[Vector3D] = None
        self._last_completed_pos: Optional[Vector3D] = None

    @property
    def name(self) -> str:
        return self._config.name

    @property
    def completed_waypoints(self) -> tuple[str, ...]:
        """Nomes dos vértices já concluídos (60 s completos)."""
        return tuple(self._completed_waypoints)

    def reset(self) -> None:
        self._controller.reset()
        self._current_index = 0
        self._completed_waypoints.clear()
        self._retreat_target = None
        self._last_completed_pos = None

    def get_takeoff_altitude_m(self) -> float:
        return self._config.takeoff_altitude_m

    def get_hold_duration_s(self) -> float:
        return self._config.hold_duration_s

    def get_soft_landing_max_vz_mps(self) -> float:
        return self._config.soft_landing_max_vz_mps

    def get_wait_recovery_timeout_s(self) -> float:
        return self._config.wait_recovery_timeout_s

    def get_progress_summary(self) -> dict[str, Any]:
        return {
            "completed_waypoints": list(self._completed_waypoints),
            "total_waypoints": len(self._config.waypoints),
            "current_index": self._current_index,
        }

    def compute_step(
        self,
        state: MissionState,
        telemetry: Telemetry,
        hold_elapsed_s: float,
        state_elapsed_s: float,
        perception_data: Optional[PerceptionResult] = None,
    ) -> StrategyAction:
        # Projeto 1 não utiliza percepção visual de balões
        _ = perception_data

        # Perda de posição estimada durante execução -> WAIT_RECOVERY
        if state in EXECUTION_STATES and not telemetry.position_valid:
            return StrategyAction(
                velocity_command=VelocityCommand.zero(telemetry.timestamp),
                event=MissionEvent.DETECTION_OR_ESTIMATE_LOST,
                note="Posição estimada inválida; entrando em WAIT_RECOVERY.",
            )

        if state is MissionState.TAKEOFF:
            alt_err = abs(telemetry.altitude_m - self._config.takeoff_altitude_m)
            if (
                alt_err <= self._config.altitude_tolerance_m
                and telemetry.vertical_speed <= self._config.hover_max_vz_mps
            ):
                return StrategyAction(
                    velocity_command=VelocityCommand.zero(telemetry.timestamp),
                    event=MissionEvent.TAKEOFF_COMPLETE,
                    target_name="TAKEOFF",
                    note=f"Altura de decolagem atingida ({telemetry.altitude_m:.2f} m).",
                )
            return StrategyAction(
                velocity_command=None,
                target_name="TAKEOFF",
                note="Subindo até altitude nominal de decolagem.",
            )

        if state is MissionState.SEARCH_OR_MOVE:
            if self._current_index >= len(self._config.waypoints):
                return StrategyAction(
                    velocity_command=VelocityCommand.zero(telemetry.timestamp),
                    event=MissionEvent.ALL_TARGETS_COMPLETE,
                    target_name="RETURN_A",
                    note="Todos os vértices do quadrado concluídos; iniciando retorno a A.",
                )

            wp = self._config.waypoints[self._current_index]
            dist_xy = telemetry.position.distance_xy(wp.position)
            cmd = self._proportional_goto(telemetry, wp.position)
            approach_trigger_m = max(0.45, self._config.xy_tolerance_m * 1.5)

            if dist_xy <= approach_trigger_m:
                return StrategyAction(
                    velocity_command=cmd,
                    event=MissionEvent.TARGET_SELECTED,
                    is_approach_phase=True,
                    target_name=wp.name,
                    distance_est_m=dist_xy,
                    note=f"Vértice {wp.name} alcançado para aproximação fina.",
                )
            return StrategyAction(
                velocity_command=cmd,
                target_name=wp.name,
                distance_est_m=dist_xy,
                note=f"Deslocando até vértice {wp.name} (d={dist_xy:.2f} m).",
            )

        if state is MissionState.APPROACH:
            wp = self._current_waypoint()
            if wp is None:
                return StrategyAction(
                    velocity_command=VelocityCommand.zero(telemetry.timestamp),
                    event=MissionEvent.ALL_TARGETS_COMPLETE,
                )

            dist_xy = telemetry.position.distance_xy(wp.position)
            if self._is_within_vertex_criteria(telemetry, wp):
                return StrategyAction(
                    velocity_command=VelocityCommand.zero(telemetry.timestamp),
                    event=MissionEvent.ENTERED_TOLERANCE,
                    is_approach_phase=True,
                    target_name=wp.name,
                    distance_est_m=dist_xy,
                    note=f"Dentro das tolerâncias T01 no vértice {wp.name}; iniciando HOLD.",
                )

            cmd = self._proportional_goto(telemetry, wp.position)
            return StrategyAction(
                velocity_command=cmd,
                is_approach_phase=True,
                target_name=wp.name,
                distance_est_m=dist_xy,
                note=f"Aproximando vértice {wp.name} (d_xy={dist_xy:.2f} m).",
            )

        if state is MissionState.HOLD:
            wp = self._current_waypoint()
            if wp is None:
                return StrategyAction(
                    velocity_command=VelocityCommand.zero(telemetry.timestamp),
                    event=MissionEvent.ALL_TARGETS_COMPLETE,
                )

            dist_xy = telemetry.position.distance_xy(wp.position)
            if not self._is_within_vertex_criteria(telemetry, wp):
                return StrategyAction(
                    velocity_command=self._proportional_goto(telemetry, wp.position),
                    event=MissionEvent.LEFT_TOLERANCE,
                    is_approach_phase=True,
                    target_name=wp.name,
                    distance_est_m=dist_xy,
                    note=f"Saiu da tolerância T01 no vértice {wp.name}; reiniciando 60 s.",
                )

            if hold_elapsed_s >= wp.hold_duration_s:
                self._completed_waypoints.append(wp.name)
                self._last_completed_pos = wp.position
                self._current_index += 1
                self._retreat_target = self._compute_retreat_target(wp.position)
                logger.info(
                    "Vértice %s concluído (%d/%d) após %.2f s contínuos.",
                    wp.name,
                    len(self._completed_waypoints),
                    len(self._config.waypoints),
                    hold_elapsed_s,
                )
                return StrategyAction(
                    velocity_command=VelocityCommand.zero(telemetry.timestamp),
                    event=MissionEvent.HOLD_COMPLETE,
                    target_name=wp.name,
                    distance_est_m=dist_xy,
                    note=f"Permanência de {wp.hold_duration_s:.0f} s concluída em {wp.name}.",
                )

            # Mantém voo pairado suave centrado no vértice
            cmd = self._gentle_hold_command(telemetry, wp.position)
            return StrategyAction(
                velocity_command=cmd,
                is_approach_phase=True,
                target_name=wp.name,
                distance_est_m=dist_xy,
                note=f"HOLD em {wp.name}: {hold_elapsed_s:.1f}/{wp.hold_duration_s:.0f} s.",
            )

        if state is MissionState.RETREAT:
            if self._config.retreat_distance_m <= 1e-6 or self._retreat_target is None:
                return StrategyAction(
                    velocity_command=VelocityCommand.zero(telemetry.timestamp),
                    event=MissionEvent.RETREAT_COMPLETE,
                    note="Vértice desocupado.",
                )

            moved_from_vertex = (
                telemetry.position.distance_xy(self._last_completed_pos)
                if self._last_completed_pos is not None
                else self._config.retreat_distance_m
            )
            dist_to_retreat = telemetry.position.distance_xy(self._retreat_target)
            if (
                moved_from_vertex >= self._config.retreat_distance_m * 0.90
                or dist_to_retreat <= 0.15
            ):
                self._retreat_target = None
                return StrategyAction(
                    velocity_command=VelocityCommand.zero(telemetry.timestamp),
                    event=MissionEvent.RETREAT_COMPLETE,
                    note="Afastamento do vértice concluído.",
                )

            cmd = self._proportional_goto(telemetry, self._retreat_target)
            return StrategyAction(
                velocity_command=cmd,
                target_name="RETREAT",
                distance_est_m=dist_to_retreat,
                note="Deixando a área do vértice concluído.",
            )

        if state is MissionState.WAIT_RECOVERY:
            if telemetry.position_valid:
                return StrategyAction(
                    velocity_command=VelocityCommand.zero(telemetry.timestamp),
                    event=MissionEvent.RECOVERED,
                    note="Posição estimada recuperada.",
                )
            if state_elapsed_s >= self._config.wait_recovery_timeout_s:
                return StrategyAction(
                    velocity_command=VelocityCommand.zero(telemetry.timestamp),
                    event=MissionEvent.RECOVERY_TIMEOUT,
                    note="Tempo limite de WAIT_RECOVERY atingido; retornando à busca.",
                )
            return StrategyAction(
                velocity_command=VelocityCommand.zero(telemetry.timestamp),
                note="Pairando e aguardando recuperação da posição estimada.",
            )

        if state is MissionState.RETURN:
            ret_pos = self._config.return_point
            dist_xy = telemetry.position.distance_xy(ret_pos)
            alt_err = abs(telemetry.altitude_m - ret_pos.z)
            if (
                dist_xy <= self._config.xy_tolerance_m
                and alt_err <= self._config.altitude_tolerance_m
                and telemetry.horizontal_speed <= self._config.hover_max_vxy_mps
                and telemetry.vertical_speed <= self._config.hover_max_vz_mps
            ):
                return StrategyAction(
                    velocity_command=VelocityCommand.zero(telemetry.timestamp),
                    event=MissionEvent.RETURN_COMPLETE,
                    target_name="RETURN_A",
                    distance_est_m=dist_xy,
                    note="Retorno ao ponto A estabilizado; iniciando pouso suave.",
                )

            cmd = self._proportional_goto(telemetry, ret_pos)
            return StrategyAction(
                velocity_command=cmd,
                is_approach_phase=(dist_xy <= 0.45),
                target_name="RETURN_A",
                distance_est_m=dist_xy,
                note=f"Retornando ao ponto inicial A (d_xy={dist_xy:.2f} m).",
            )

        return StrategyAction(velocity_command=VelocityCommand.zero(telemetry.timestamp))

    # ------------------------------------------------------------------
    # Utilitários internos
    # ------------------------------------------------------------------

    def _current_waypoint(self) -> Optional[Waypoint]:
        if 0 <= self._current_index < len(self._config.waypoints):
            return self._config.waypoints[self._current_index]
        return None

    def _is_within_vertex_criteria(self, telemetry: Telemetry, wp: Waypoint) -> bool:
        dist_xy = telemetry.position.distance_xy(wp.position)
        alt_err = abs(telemetry.altitude_m - wp.position.z)
        return (
            dist_xy <= self._config.xy_tolerance_m
            and alt_err <= self._config.altitude_tolerance_m
            and telemetry.horizontal_speed <= self._config.hover_max_vxy_mps
            and telemetry.vertical_speed <= self._config.hover_max_vz_mps
        )

    def _proportional_goto(
        self,
        telemetry: Telemetry,
        target: Vector3D,
        *,
        is_approach: bool = False,
    ) -> VelocityCommand:
        return self._controller.compute(telemetry, target, is_approach=is_approach)

    def _gentle_hold_command(self, telemetry: Telemetry, target: Vector3D) -> VelocityCommand:
        """Pequena correção amortecida para manter o drone centrado dentro de T01."""
        return self._controller.compute_station_keeping(telemetry, target)

    def _compute_retreat_target(self, from_pos: Vector3D) -> Vector3D:
        """Define ponto de saída ao longo da direção do próximo vértice ou ponto de retorno."""
        next_pos = (
            self._config.waypoints[self._current_index].position
            if self._current_index < len(self._config.waypoints)
            else self._config.return_point
        )
        dx = next_pos.x - from_pos.x
        dy = next_pos.y - from_pos.y
        dist = math.hypot(dx, dy)
        if dist < 1e-6:
            return from_pos
        step = min(self._config.retreat_distance_m, dist)
        return Vector3D(
            x=from_pos.x + step * (dx / dist),
            y=from_pos.y + step * (dy / dist),
            z=from_pos.z,
        )
