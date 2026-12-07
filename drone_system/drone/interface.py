"""Interface abstrata (`DroneInterface`) que desacopla a lógica de missão do hardware.

Tanto o `DroneSimulator` (execução offline) quanto o `AndroidBridgeAdapter`
(comunicação TCP/Wi-Fi com o aplicativo Android / DJI Mobile SDK v5) implementam
exatamente este contrato.
"""

from __future__ import annotations

from abc import ABC, abstractmethod
from typing import Callable, Optional

from core.models import CameraFrame, ConnectionState, Telemetry


class DroneInterface(ABC):
    """Contrato único de controle, telemetria e vídeo da aeronave."""

    @abstractmethod
    def connect(self) -> bool:
        """Inicializa a conexão com o backend (simulador ou servidor TCP)."""

    @abstractmethod
    def disconnect(self) -> None:
        """Encerra a conexão e libera recursos de forma segura."""

    @abstractmethod
    def is_connected(self) -> bool:
        """Indica se o backend está conectado e pronto para operar."""

    @abstractmethod
    def get_connection_state(self) -> ConnectionState:
        """Retorna o estado detalhado da conexão."""

    @abstractmethod
    def is_communication_healthy(self) -> bool:
        """Indica se a telemetria está ativa dentro do timeout do watchdog."""

    @abstractmethod
    def takeoff(self, target_altitude_m: float = 1.80) -> bool:
        """Comanda decolagem vertical até `target_altitude_m` (em metros)."""

    @abstractmethod
    def land(self, max_vz_mps: float = 0.50) -> bool:
        """Comanda pouso suave com velocidade vertical limitada a `max_vz_mps`."""

    @abstractmethod
    def return_to_home(self) -> bool:
        """Comanda retorno controlado ao ponto inicial no referencial local."""

    @abstractmethod
    def send_velocity_command(
        self,
        vx: float,
        vy: float,
        vz: float,
        yaw_rate: float = 0.0,
    ) -> bool:
        """Envia comando de velocidade (m/s e rad/s) no referencial local."""

    @abstractmethod
    def emergency_hover(self, reason: str = "emergency") -> bool:
        """Zera imediatamente todas as velocidades e mantém o drone em voo pairado."""

    @abstractmethod
    def get_telemetry(self) -> Optional[Telemetry]:
        """Retorna a amostra de telemetria mais recente, ou `None` se indisponível."""

    @abstractmethod
    def get_latest_frame(self) -> Optional[CameraFrame]:
        """Retorna o frame de câmera mais recente, ou `None` se indisponível."""

    def set_watchdog_callback(self, callback: Optional[Callable[[str], None]]) -> None:
        """Registra callback opcional invocado imediatamente em falha de comunicação."""
        # Implementação padrão no-op para backends sem enlace de rede externo.
        _ = callback
