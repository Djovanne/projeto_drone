"""Interface base `MissionStrategy` e fábrica de estratégias de missão.

A assinatura `compute_step(..., perception_data: Optional[PerceptionResult] = None)`
garante desacoplamento completo no `MissionManager`:
- `SquareFlightMission` ignora `perception_data`.
- `BalloonSearchMission` consome `perception_data` quando disponível.
"""

from __future__ import annotations

from abc import ABC, abstractmethod
from dataclasses import dataclass
from typing import Any, Optional

from core.models import (
    BalloonMissionConfig,
    MissionConfig,
    PerceptionResult,
    SafetyConfig,
    SquareMissionConfig,
    Telemetry,
    VelocityCommand,
)
from states.events import MissionEvent, MissionState


@dataclass(frozen=True)
class StrategyAction:
    """Decisão produzida por uma `MissionStrategy` em um ciclo da malha de controle."""

    velocity_command: Optional[VelocityCommand] = None
    event: Optional[MissionEvent] = None
    is_approach_phase: bool = False
    target_name: str = ""
    target_color: str = ""
    distance_est_m: Optional[float] = None
    distance_unc_m: Optional[float] = None
    distance_method: str = ""
    note: str = ""


class MissionStrategy(ABC):
    """Contrato comum para estratégias específicas de cada projeto experimental."""

    @property
    @abstractmethod
    def name(self) -> str:
        """Nome legível da missão configurada."""

    @abstractmethod
    def reset(self) -> None:
        """Reinicia o estado interno da estratégia para uma nova execução."""

    @abstractmethod
    def compute_step(
        self,
        state: MissionState,
        telemetry: Telemetry,
        hold_elapsed_s: float,
        state_elapsed_s: float,
        perception_data: Optional[PerceptionResult] = None,
    ) -> StrategyAction:
        """Calcula o comando de movimento e/ou evento de transição para o estado atual."""

    @abstractmethod
    def get_takeoff_altitude_m(self) -> float:
        """Altitude alvo de decolagem (m)."""

    @abstractmethod
    def get_hold_duration_s(self) -> float:
        """Duração exigida de permanência contínua em `HOLD` (s)."""

    @abstractmethod
    def get_soft_landing_max_vz_mps(self) -> float:
        """Velocidade vertical máxima permitida no pouso suave (m/s)."""

    @abstractmethod
    def get_wait_recovery_timeout_s(self) -> float:
        """Tempo máximo de espera no estado `WAIT_RECOVERY` (s)."""

    @abstractmethod
    def get_progress_summary(self) -> dict[str, Any]:
        """Resumo estruturado de progresso (vértices ou balões concluídos)."""


def create_mission_strategy(
    mission_config: MissionConfig,
    safety_config: Optional[SafetyConfig] = None,
) -> MissionStrategy:
    """Instancia `SquareFlightMission` ou `BalloonSearchMission` a partir do YAML."""
    from control.motion_controllers import VelocityLimiter
    from missions.balloon_search import BalloonSearchMission
    from missions.square_flight import SquareFlightMission

    limiter = (
        VelocityLimiter.from_safety_config(safety_config)
        if safety_config is not None
        else None
    )
    if isinstance(mission_config, SquareMissionConfig):
        return SquareFlightMission(mission_config, velocity_limiter=limiter)
    if isinstance(mission_config, BalloonMissionConfig):
        return BalloonSearchMission(mission_config, velocity_limiter=limiter)
    raise ValueError(f"Tipo de configuração de missão não suportado: {type(mission_config)}")
