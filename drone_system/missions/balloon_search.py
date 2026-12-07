"""Estratégia do Projeto 2 — Busca e Aproximação de Balões (Requisitos R01–R09).

Consome `PerceptionResult` opcional (`perception_data`), seleciona apenas balões
de cores-alvo ainda NÃO concluídos, aproxima-se até `0 < d <= 0,05 m`, mantém
permanência contínua de 60 s (reiniciando se sair da faixa ou perder o alvo),
recua com segurança (`RETREAT`) e registra o balão como concluído para impedir
contagem duplicada (R04).
"""

from __future__ import annotations

from dataclasses import dataclass
import logging
import math
from typing import Any, Optional

from control.motion_controllers import ApproachController, VelocityLimiter
from core.models import (
    BalloonDetection,
    BalloonMissionConfig,
    DistanceEstimate,
    PerceptionResult,
    Telemetry,
    Vector3D,
    VelocityCommand,
)
from missions.base import MissionStrategy, StrategyAction
from states.events import MissionEvent, MissionState

logger = logging.getLogger(__name__)


@dataclass(frozen=True)
class CompletedBalloon:
    """Registro persistente em missão de um balão-alvo já confirmado por 60 s (R04)."""

    balloon_id: str
    color: str
    estimated_position: Vector3D
    completed_at: float


class BalloonSearchMission(MissionStrategy):
    """Estratégia do Projeto 2 integrada à máquina de estados compartilhada."""

    def __init__(
        self,
        config: BalloonMissionConfig,
        velocity_limiter: Optional[VelocityLimiter] = None,
    ) -> None:
        self._config = config
        self._controller = ApproachController(
            gains=config.control,
            target_distance_min_m=config.target_distance_min_m,
            target_distance_max_m=config.target_distance_max_m,
            limiter=velocity_limiter,
        )
        self._completed_balloons: list[CompletedBalloon] = []
        self._confirmation_frames: int = 0
        self._active_target_id: str = ""
        self._active_target_color: str = ""
        self._active_target_world_pos: Optional[Vector3D] = None
        self._retreat_origin: Optional[Vector3D] = None
        self._retreat_heading: float = 0.0
        self._target_counter: int = 0

    @property
    def name(self) -> str:
        return self._config.name

    @property
    def completed_balloons(self) -> tuple[CompletedBalloon, ...]:
        """Balões já concluídos (60 s contínuos + afastamento), impedindo duplicação."""
        return tuple(self._completed_balloons)

    def reset(self) -> None:
        self._controller.reset()
        self._completed_balloons.clear()
        self._confirmation_frames = 0
        self._active_target_id = ""
        self._active_target_color = ""
        self._active_target_world_pos = None
        self._retreat_origin = None
        self._retreat_heading = 0.0
        self._target_counter = 0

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
            "completed_balloons": [
                {
                    "id": b.balloon_id,
                    "color": b.color,
                    "position": b.estimated_position.as_tuple(),
                }
                for b in self._completed_balloons
            ],
            "completed_count": len(self._completed_balloons),
            "active_target_id": self._active_target_id,
            "active_target_color": self._active_target_color,
        }

    def compute_step(
        self,
        state: MissionState,
        telemetry: Telemetry,
        hold_elapsed_s: float,
        state_elapsed_s: float,
        perception_data: Optional[PerceptionResult] = None,
    ) -> StrategyAction:
        if state is MissionState.TAKEOFF:
            alt_err = abs(telemetry.altitude_m - self._config.takeoff_altitude_m)
            if alt_err <= self._config.altitude_tolerance_m and telemetry.vertical_speed <= 0.10:
                return StrategyAction(
                    velocity_command=VelocityCommand.zero(telemetry.timestamp),
                    event=MissionEvent.TAKEOFF_COMPLETE,
                    target_name="TAKEOFF",
                    note=f"Decolagem concluída em {telemetry.altitude_m:.2f} m.",
                )
            return StrategyAction(
                velocity_command=None,
                target_name="TAKEOFF",
                note="Subindo até altura nominal de busca.",
            )

        if state is MissionState.SEARCH_OR_MOVE:
            candidate = self._extract_valid_target(
                telemetry, perception_data, exclude_completed=True
            )
            if candidate is not None:
                det, est, world_pos = candidate
                self._confirmation_frames += 1
                if self._confirmation_frames >= self._config.search.min_confirmation_frames:
                    self._target_counter += 1
                    self._active_target_id = f"balloon_{det.color}_{self._target_counter}"
                    self._active_target_color = det.color
                    self._active_target_world_pos = world_pos
                    self._confirmation_frames = 0
                    return StrategyAction(
                        velocity_command=VelocityCommand.zero(telemetry.timestamp),
                        event=MissionEvent.TARGET_SELECTED,
                        is_approach_phase=True,
                        target_name=self._active_target_id,
                        target_color=det.color,
                        distance_est_m=est.distance_m,
                        distance_unc_m=est.uncertainty_m,
                        distance_method=est.method.value,
                        note=f"Alvo {self._active_target_id} confirmado (d={est.distance_m:.2f} m).",
                    )
                return StrategyAction(
                    velocity_command=VelocityCommand.zero(telemetry.timestamp),
                    target_name=f"confirming_{det.color}",
                    target_color=det.color,
                    distance_est_m=est.distance_m,
                    distance_unc_m=est.uncertainty_m,
                    distance_method=est.method.value,
                    note=(
                        f"Confirmando balão {det.color} "
                        f"({self._confirmation_frames}/{self._config.search.min_confirmation_frames})."
                    ),
                )

            self._confirmation_frames = 0
            total_scan_limit = (
                self._config.search.full_scan_timeout_s
                * self._config.search.max_search_cycles_without_target
            )
            if state_elapsed_s >= total_scan_limit:
                return StrategyAction(
                    velocity_command=VelocityCommand.zero(telemetry.timestamp),
                    event=MissionEvent.ALL_TARGETS_COMPLETE,
                    note="Varredura concluída sem novos balões-alvo; iniciando retorno.",
                )

            # Varredura rotacional controlada mantendo altitude nominal
            vz = self._config.control.kp_vertical * (
                self._config.takeoff_altitude_m - telemetry.altitude_m
            )
            cmd = VelocityCommand(
                vx=0.0,
                vy=0.0,
                vz=vz,
                yaw_rate=self._config.search.yaw_step_radps,
                timestamp=telemetry.timestamp,
            )
            return StrategyAction(
                velocity_command=cmd,
                target_name="SEARCHING",
                note=f"Procurando balões-alvo ({state_elapsed_s:.1f}/{total_scan_limit:.0f} s).",
            )

        if state is MissionState.APPROACH:
            candidate = self._extract_valid_target(
                telemetry, perception_data, exclude_completed=False
            )
            if candidate is None:
                return StrategyAction(
                    velocity_command=VelocityCommand.zero(telemetry.timestamp),
                    event=MissionEvent.DETECTION_OR_ESTIMATE_LOST,
                    target_name=self._active_target_id,
                    target_color=self._active_target_color,
                    note="Perdeu detecção ou estimativa do balão durante aproximação.",
                )

            det, est, world_pos = candidate
            assert est.distance_m is not None
            d = est.distance_m
            self._active_target_color = det.color
            self._active_target_world_pos = world_pos

            # Se o alvo agora coincidir com um já concluído (troca acidental de alvo), retorna à busca
            if self._is_already_completed(det.color, world_pos):
                return StrategyAction(
                    velocity_command=VelocityCommand.zero(telemetry.timestamp),
                    event=MissionEvent.DETECTION_OR_ESTIMATE_LOST,
                    target_name=self._active_target_id,
                    target_color=det.color,
                    note="Alvo detectado já foi concluído anteriormente; evitando duplicidade.",
                )

            # Verifica entrada na faixa R04: 0 < d <= 0,05 m
            if self._is_in_hold_distance(d) and abs(est.center_offset_x_norm) <= 0.35:
                return StrategyAction(
                    velocity_command=VelocityCommand.zero(telemetry.timestamp),
                    event=MissionEvent.ENTERED_TOLERANCE,
                    is_approach_phase=True,
                    target_name=self._active_target_id,
                    target_color=det.color,
                    distance_est_m=d,
                    distance_unc_m=est.uncertainty_m,
                    distance_method=est.method.value,
                    note=f"Entrou na faixa 0 < d <= 5 cm (d={d:.3f} m); iniciando HOLD de 60 s.",
                )

            cmd = self._compute_approach_velocity(telemetry, est)
            is_close = d <= self._config.control.approach_slowdown_distance_m
            return StrategyAction(
                velocity_command=cmd,
                is_approach_phase=is_close,
                target_name=self._active_target_id,
                target_color=det.color,
                distance_est_m=d,
                distance_unc_m=est.uncertainty_m,
                distance_method=est.method.value,
                note=f"Aproximando balão {det.color} (d={d:.3f} m).",
            )

        if state is MissionState.HOLD:
            candidate = self._extract_valid_target(
                telemetry, perception_data, exclude_completed=False
            )
            if candidate is None:
                return StrategyAction(
                    velocity_command=VelocityCommand.zero(telemetry.timestamp),
                    event=MissionEvent.DETECTION_OR_ESTIMATE_LOST,
                    is_approach_phase=True,
                    target_name=self._active_target_id,
                    target_color=self._active_target_color,
                    note="Perdeu alvo ou estimativa durante HOLD; zerando 60 s.",
                )

            det, est, world_pos = candidate
            assert est.distance_m is not None
            d = est.distance_m
            self._active_target_world_pos = world_pos

            if not self._is_in_hold_distance(d):
                return StrategyAction(
                    velocity_command=self._compute_approach_velocity(telemetry, est),
                    event=MissionEvent.LEFT_TOLERANCE,
                    is_approach_phase=True,
                    target_name=self._active_target_id,
                    target_color=det.color,
                    distance_est_m=d,
                    distance_unc_m=est.uncertainty_m,
                    distance_method=est.method.value,
                    note=f"Saiu da faixa 0 < d <= 5 cm (d={d:.3f} m); reiniciando 60 s.",
                )

            if hold_elapsed_s >= self._config.hold_duration_s:
                completed = CompletedBalloon(
                    balloon_id=self._active_target_id or f"balloon_{det.color}_{self._target_counter}",
                    color=det.color,
                    estimated_position=world_pos,
                    completed_at=telemetry.timestamp,
                )
                self._completed_balloons.append(completed)
                self._retreat_origin = telemetry.position
                self._retreat_heading = telemetry.yaw
                logger.info(
                    "Balão concluído (R04): id=%s, cor=%s, pos=%s, hold=%.2f s",
                    completed.balloon_id,
                    completed.color,
                    completed.estimated_position.as_tuple(),
                    hold_elapsed_s,
                )
                return StrategyAction(
                    velocity_command=VelocityCommand.zero(telemetry.timestamp),
                    event=MissionEvent.HOLD_COMPLETE,
                    is_approach_phase=True,
                    target_name=completed.balloon_id,
                    target_color=completed.color,
                    distance_est_m=d,
                    distance_unc_m=est.uncertainty_m,
                    distance_method=est.method.value,
                    note=f"Balão {completed.balloon_id} concluído após 60 s; iniciando RETREAT.",
                )

            return StrategyAction(
                velocity_command=VelocityCommand.zero(telemetry.timestamp),
                is_approach_phase=True,
                target_name=self._active_target_id,
                target_color=det.color,
                distance_est_m=d,
                distance_unc_m=est.uncertainty_m,
                distance_method=est.method.value,
                note=f"HOLD no balão {det.color}: {hold_elapsed_s:.1f}/{self._config.hold_duration_s:.0f} s (d={d:.3f} m).",
            )

        if state is MissionState.RETREAT:
            if self._retreat_origin is None:
                self._retreat_origin = telemetry.position
                self._retreat_heading = telemetry.yaw

            retreated_m = telemetry.position.distance_xy(self._retreat_origin)
            if retreated_m >= self._config.retreat_distance_m:
                finished_id = self._active_target_id
                self._active_target_id = ""
                self._active_target_color = ""
                self._active_target_world_pos = None
                self._retreat_origin = None
                return StrategyAction(
                    velocity_command=VelocityCommand.zero(telemetry.timestamp),
                    event=MissionEvent.RETREAT_COMPLETE,
                    note=f"Recuo de {retreated_m:.2f} m concluído após {finished_id}.",
                )

            # Recua em sentido oposto à orientação atual de observação
            cmd = self._controller.compute_retreat(
                telemetry,
                retreat_heading_rad=self._retreat_heading,
                target_altitude_m=self._config.takeoff_altitude_m,
            )
            return StrategyAction(
                velocity_command=cmd,
                is_approach_phase=True,
                target_name=self._active_target_id,
                target_color=self._active_target_color,
                distance_est_m=retreated_m,
                note=f"Recuando do balão ({retreated_m:.2f}/{self._config.retreat_distance_m:.2f} m).",
            )

        if state is MissionState.WAIT_RECOVERY:
            candidate = self._extract_valid_target(
                telemetry, perception_data, exclude_completed=True
            )
            if candidate is not None:
                return StrategyAction(
                    velocity_command=VelocityCommand.zero(telemetry.timestamp),
                    event=MissionEvent.RECOVERED,
                    target_name=self._active_target_id,
                    target_color=candidate[0].color,
                    note="Detecção/estimativa recuperada; retomando busca/aproximação.",
                )
            if state_elapsed_s >= self._config.wait_recovery_timeout_s:
                self._active_target_id = ""
                self._active_target_color = ""
                self._active_target_world_pos = None
                return StrategyAction(
                    velocity_command=VelocityCommand.zero(telemetry.timestamp),
                    event=MissionEvent.RECOVERY_TIMEOUT,
                    note=(
                        f"Timeout de {self._config.wait_recovery_timeout_s:.1f} s em WAIT_RECOVERY; "
                        "retornando a SEARCH_OR_MOVE."
                    ),
                )
            return StrategyAction(
                velocity_command=VelocityCommand.zero(telemetry.timestamp),
                target_name=self._active_target_id,
                target_color=self._active_target_color,
                note="Pairando e aguardando recuperação do alvo.",
            )

        if state is MissionState.RETURN:
            home = Vector3D(0.0, 0.0, self._config.takeoff_altitude_m)
            dist_xy = telemetry.position.distance_xy(home)
            alt_err = abs(telemetry.altitude_m - home.z)
            if (
                dist_xy <= 0.30
                and alt_err <= self._config.altitude_tolerance_m
                and telemetry.horizontal_speed <= 0.20
                and telemetry.vertical_speed <= 0.10
            ):
                return StrategyAction(
                    velocity_command=VelocityCommand.zero(telemetry.timestamp),
                    event=MissionEvent.RETURN_COMPLETE,
                    target_name="RETURN_HOME",
                    distance_est_m=dist_xy,
                    note="Retorno à posição de partida estabilizado; iniciando pouso suave.",
                )

            cmd = self._controller.compute_return_home(telemetry, home)
            return StrategyAction(
                velocity_command=cmd,
                is_approach_phase=(dist_xy <= 0.45),
                target_name="RETURN_HOME",
                distance_est_m=dist_xy,
                note=f"Retornando ao ponto inicial (d_xy={dist_xy:.2f} m).",
            )

        return StrategyAction(velocity_command=VelocityCommand.zero(telemetry.timestamp))

    # ------------------------------------------------------------------
    # Utilitários internos de filtragem, exclusão de concluídos e controle
    # ------------------------------------------------------------------

    def _is_in_hold_distance(self, distance_m: float) -> bool:
        return self._config.target_distance_min_m < distance_m <= self._config.target_distance_max_m

    def _extract_valid_target(
        self,
        telemetry: Telemetry,
        perception_data: Optional[PerceptionResult],
        *,
        exclude_completed: bool,
    ) -> Optional[tuple[BalloonDetection, DistanceEstimate, Vector3D]]:
        if perception_data is None or not perception_data.valid:
            return None
        det = perception_data.selected_target
        est = perception_data.distance_estimate
        if det is None or est is None or not est.valid or est.distance_m is None:
            return None
        if not det.is_target or det.color.lower() not in self._config.target_colors:
            return None

        world_pos = self._estimate_balloon_world_position(telemetry, est)
        if exclude_completed and self._is_already_completed(det.color.lower(), world_pos):
            return None
        return (det, est, world_pos)

    def _estimate_balloon_world_position(
        self,
        telemetry: Telemetry,
        est: DistanceEstimate,
    ) -> Vector3D:
        assert est.distance_m is not None
        center_dist = max(
            0.10,
            est.distance_m
            + self._config.estimation.camera_to_prop_offset_m
            + (self._config.estimation.balloon_diameter_m / 2.0),
        )
        # Convenção da câmera: center_offset_x_norm > 0 está à direita (-yaw)
        bearing = telemetry.yaw - (est.center_offset_x_norm * 0.55)
        bx = telemetry.x + center_dist * math.cos(bearing)
        by = telemetry.y + center_dist * math.sin(bearing)
        bz = telemetry.z - (est.center_offset_y_norm * center_dist * 0.35)
        return Vector3D(x=bx, y=by, z=bz)

    def _is_already_completed(self, color: str, candidate_pos: Vector3D) -> bool:
        radius = self._config.search.completed_target_exclusion_radius_m
        for completed in self._completed_balloons:
            if (
                completed.color == color
                and completed.estimated_position.distance_xy(candidate_pos) <= radius
            ):
                return True
        return False

    def _compute_approach_velocity(
        self,
        telemetry: Telemetry,
        est: DistanceEstimate,
    ) -> VelocityCommand:
        return self._controller.compute(telemetry, est)
