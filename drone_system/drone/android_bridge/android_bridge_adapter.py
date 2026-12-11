"""Adaptador `AndroidBridgeAdapter` que implementa `DroneInterface` sobre TCP/Wi-Fi.

Envia apenas comandos genéricos de alto nível (`takeoff`, `velocity`, `emergency_hover`,
`land`, `return_to_home`) pelo protocolo binário multiplexado de 9 bytes. O aplicativo
Android traduz esses comandos para o DJI Mobile SDK v5.

Inclui watchdog de comunicação configurável (padrão 0,5 s): caso a telemetria cesse ou
o socket caia, bloqueia comandos de movimento e aciona imediatamente o callback de falha.
"""

from __future__ import annotations

import logging
import threading
from typing import Callable, Optional

from communication.protocol import (
    build_emergency_hover_command,
    build_land_command,
    build_return_to_home_command,
    build_takeoff_command,
    build_velocity_command,
)
from communication.tcp_server import DroneTCPServer
from core.models import CameraFrame, ConnectionState, NetworkConfig, Telemetry
from drone.interface import DroneInterface

logger = logging.getLogger(__name__)


class AndroidBridgeAdapter(DroneInterface):
    """Ponte funcional PC <-> Android implementando o contrato `DroneInterface`."""

    def __init__(
        self,
        network_config: NetworkConfig,
        on_watchdog_timeout: Optional[Callable[[str], None]] = None,
        announce_console: bool = True,
        on_manual_override: Optional[Callable[[str], None]] = None,
    ) -> None:
        self._network_config = network_config
        self._lock = threading.RLock()
        self._external_watchdog_cb = on_watchdog_timeout
        self._external_manual_override_cb = on_manual_override
        self._watchdog_tripped = False
        self._manual_override_latched = False
        self._last_failure_reason: Optional[str] = None

        self._server = DroneTCPServer(
            config=network_config,
            on_watchdog_timeout=self._handle_comm_failure,
            on_disconnect=self._handle_comm_failure,
            announce_console=announce_console,
            on_manual_override=self._handle_manual_override,
        )

    # ------------------------------------------------------------------
    # Propriedades auxiliares da ponte TCP
    # ------------------------------------------------------------------

    @property
    def bound_port(self) -> int:
        """Porta TCP efetivamente aberta pelo servidor."""
        return self._server.bound_port

    @property
    def local_addresses(self) -> tuple[str, ...]:
        """Endereços IPv4 locais exibidos para conexão do app Android."""
        return self._server.local_addresses

    @property
    def watchdog_tripped(self) -> bool:
        """Indica se o watchdog de comunicação disparou na sessão atual."""
        with self._lock:
            return self._watchdog_tripped

    @property
    def manual_override_latched(self) -> bool:
        """Indica se houve override/Pause físico no controle RC-N2."""
        with self._lock:
            tel = self._server.get_telemetry()
            return self._manual_override_latched or (tel is not None and tel.manual_override)

    def clear_manual_override(self) -> None:
        """Limpa a trava local do adaptador após reset explícito da missão."""
        with self._lock:
            self._manual_override_latched = False

    def set_manual_override_callback(self, callback: Optional[Callable[[str], None]]) -> None:
        """Registra callback acionado imediatamente quando o Android sinaliza override/Pause no RC-N2."""
        with self._lock:
            self._external_manual_override_cb = callback

    @property
    def last_failure_reason(self) -> Optional[str]:
        """Descrição do último evento de falha/timeout de comunicação."""
        with self._lock:
            return self._last_failure_reason

    def wait_for_android_client(self, timeout_s: Optional[float] = None) -> bool:
        """Aguarda a conexão do app Android e o primeiro pacote de telemetria."""
        ready = self._server.wait_for_client(timeout_s=timeout_s)
        if ready:
            with self._lock:
                self._watchdog_tripped = False
                self._last_failure_reason = None
        return ready

    # ------------------------------------------------------------------
    # Implementação de DroneInterface
    # ------------------------------------------------------------------

    def connect(self) -> bool:
        """Inicia o servidor TCP aguardando o aplicativo Android na rede Wi-Fi."""
        with self._lock:
            self._watchdog_tripped = False
            self._manual_override_latched = False
            self._last_failure_reason = None
        return self._server.start()

    def disconnect(self) -> None:
        """Envia parada segura se conectado e encerra o servidor TCP."""
        if self._server.is_client_connected():
            self._server.send_command(build_emergency_hover_command(reason="adapter_disconnect"))
        self._server.stop()

    def is_connected(self) -> bool:
        """Indica se há um app Android conectado com comunicação ativa."""
        return self._server.is_client_connected()

    def get_connection_state(self) -> ConnectionState:
        return self._server.get_connection_state()

    def is_communication_healthy(self) -> bool:
        healthy = self._server.is_communication_healthy()
        if healthy:
            with self._lock:
                self._watchdog_tripped = False
        return healthy

    def set_watchdog_callback(self, callback: Optional[Callable[[str], None]]) -> None:
        with self._lock:
            self._external_watchdog_cb = callback

    def takeoff(self, target_altitude_m: float = 1.80) -> bool:
        if self.manual_override_latched:
            logger.warning("takeoff bloqueado: override manual / Pause no RC-N2 ativo.")
            return False
        if not self.is_communication_healthy():
            logger.warning("takeoff bloqueado: comunicação com app Android indisponível/watchdog.")
            return False
        cmd = build_takeoff_command(target_altitude_m=target_altitude_m)
        return self._server.send_command(cmd)

    def land(self, max_vz_mps: float = 0.50) -> bool:
        if not self._server.is_client_connected():
            logger.warning("land bloqueado: cliente Android não conectado.")
            return False
        cmd = build_land_command(max_vz_mps=max_vz_mps)
        return self._server.send_command(cmd)

    def return_to_home(self) -> bool:
        if self.manual_override_latched:
            logger.warning("return_to_home bloqueado: override manual / Pause no RC-N2 ativo.")
            return False
        if not self.is_communication_healthy():
            logger.warning("return_to_home bloqueado: comunicação com app Android indisponível.")
            return False
        cmd = build_return_to_home_command()
        return self._server.send_command(cmd)

    def send_velocity_command(
        self,
        vx: float,
        vy: float,
        vz: float,
        yaw_rate: float = 0.0,
    ) -> bool:
        if self.manual_override_latched:
            logger.warning("send_velocity_command bloqueado: override manual / Pause no RC-N2 ativo.")
            return False
        if not self.is_communication_healthy():
            logger.warning(
                "send_velocity_command bloqueado: watchdog/comunicação não saudável (estado=%s).",
                self.get_connection_state().value,
            )
            return False
        cmd = build_velocity_command(vx=vx, vy=vy, vz=vz, yaw_rate=yaw_rate)
        return self._server.send_command(cmd)

    def emergency_hover(self, reason: str = "emergency") -> bool:
        """Envia imediatamente comando `emergency_hover` mesmo em condição degradada."""
        if not self._server.is_client_connected():
            logger.warning("emergency_hover: nenhum cliente Android conectado no momento.")
            return False
        cmd = build_emergency_hover_command(reason=reason)
        return self._server.send_command(cmd)

    def get_telemetry(self) -> Optional[Telemetry]:
        return self._server.get_telemetry()

    def get_latest_frame(self) -> Optional[CameraFrame]:
        return self._server.get_latest_frame()

    # ------------------------------------------------------------------
    # Tratamento interno do watchdog e desconexão
    # ------------------------------------------------------------------

    def _handle_comm_failure(self, reason: str) -> None:
        with self._lock:
            self._watchdog_tripped = True
            self._last_failure_reason = reason
            callback = self._external_watchdog_cb

        logger.error("AndroidBridgeAdapter sinalizando falha de comunicação: %s", reason)

        # Tenta enviar parada segura caso o socket ainda esteja aberto (ex.: timeout de telemetria)
        if self._server.is_client_connected():
            self._server.send_command(build_emergency_hover_command(reason="watchdog_timeout"))

        if callback is not None:
            try:
                callback(reason)
            except Exception:
                logger.exception("Erro ao executar callback externo de watchdog.")

    def _handle_manual_override(self, reason: str) -> None:
        with self._lock:
            self._manual_override_latched = True
            self._last_failure_reason = f"manual_override:{reason}"
            callback = self._external_manual_override_cb

        logger.error(
            "AndroidBridgeAdapter recebeu override manual / Pause no RC-N2 (%s) — bloqueando comandos.",
            reason,
        )
        if callback is not None:
            try:
                callback(reason)
            except Exception:
                logger.exception("Erro ao executar callback externo de override manual.")
