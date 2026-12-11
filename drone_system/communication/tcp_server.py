"""Servidor TCP/Wi-Fi no PC para ponte com o aplicativo Android (DJI Mobile SDK v5).

Características principais:
- Conexão TCP única multiplexada com cabeçalho binário de 9 bytes (`communication.protocol`).
- Exibe claramente no log e no console os IPs locais (Wi-Fi / Hotspot) e a porta de escuta.
- Watchdog contínuo de comunicação/telemetria (padrão 0,5 s) com callback imediato.
- Envio periódico de heartbeat PC -> Android para manter o failsafe do celular sincronizado.
"""

from __future__ import annotations

from collections import deque
from dataclasses import replace
import logging
import select
import socket
import sys
import threading
import time
from typing import Any, Callable, Mapping, Optional

import cv2
import numpy as np

from communication.protocol import (
    MsgType,
    Packet,
    ProtocolError,
    StreamDecoder,
    build_heartbeat_message,
    decode_image_payload,
    decode_json_payload,
    encode_json_packet,
    parse_telemetry_dict,
)
from core.models import CameraFrame, ConnectionState, NetworkConfig, Telemetry

logger = logging.getLogger(__name__)


def get_local_ipv4_addresses() -> list[str]:
    """Descobre os endereços IPv4 locais ativos no PC (Wi-Fi, Hotspot, Ethernet, loopback)."""
    addresses: list[str] = []

    # 1. Tenta descobrir o IP da interface de rota padrão (sem enviar tráfego real)
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as probe:
            probe.connect(("8.8.8.8", 80))
            primary_ip = probe.getsockname()[0]
            if primary_ip and primary_ip not in addresses:
                addresses.append(primary_ip)
    except OSError:
        pass

    # 2. Consulta todas as interfaces IPv4 associadas ao hostname (inclui Hotspot Windows)
    try:
        for info in socket.getaddrinfo(socket.gethostname(), None, socket.AF_INET):
            ip = info[4][0]
            if ip and not ip.startswith("169.254.") and ip not in addresses:
                addresses.append(ip)
    except OSError:
        pass

    if "127.0.0.1" not in addresses:
        addresses.append("127.0.0.1")

    return addresses


class DroneTCPServer:
    """Servidor TCP threaded com watchdog para comunicação PC <-> Android."""

    def __init__(
        self,
        config: NetworkConfig,
        on_watchdog_timeout: Optional[Callable[[str], None]] = None,
        on_disconnect: Optional[Callable[[str], None]] = None,
        announce_console: bool = True,
        on_link_metric: Optional[Callable[[dict[str, Any]], None]] = None,
        metrics_buffer_size: int = 4096,
        on_manual_override: Optional[Callable[[str], None]] = None,
    ) -> None:
        self._config = config
        self._on_watchdog_timeout = on_watchdog_timeout
        self._on_disconnect = on_disconnect
        self._announce_console = announce_console
        self._on_link_metric = on_link_metric
        self._on_manual_override = on_manual_override

        self._server_socket: Optional[socket.socket] = None
        self._client_socket: Optional[socket.socket] = None
        self._client_addr: Optional[tuple[str, int]] = None
        self._bound_port: int = config.port
        self._local_addresses: list[str] = []

        self._stop_event = threading.Event()
        self._state_lock = threading.RLock()
        self._send_lock = threading.Lock()

        self._connection_state = ConnectionState.DISCONNECTED
        self._latest_telemetry: Optional[Telemetry] = None
        self._latest_frame: Optional[CameraFrame] = None
        self._last_ack: Optional[dict[str, Any]] = None
        self._frame_counter: int = 0
        self._seq_counter: int = 0

        self._last_telemetry_monotonic: Optional[float] = None
        self._next_heartbeat_monotonic: float = 0.0
        self._consecutive_send_timeouts: int = 0
        self._watchdog_triggered: bool = False
        self._had_telemetry: bool = False
        self._manual_override_reported: bool = False

        # Instrumentação leve de temporização de envio (PC -> Android) e recepção (Android -> PC)
        self._metrics_buffer: deque[dict[str, Any]] = deque(maxlen=max(64, int(metrics_buffer_size)))
        self._last_tx_mono: Optional[float] = None
        self._last_tx_wall: Optional[float] = None
        self._last_dt_tx_ms: Optional[float] = None
        self._last_rx_mono: Optional[float] = None
        self._last_rx_wall: Optional[float] = None
        self._last_dt_rx_ms: Optional[float] = None
        self._last_rtt_est_ms: Optional[float] = None
        self._total_tx_pc: int = 0
        self._total_rx_pc: int = 0

        self._accept_thread: Optional[threading.Thread] = None
        self._recv_thread: Optional[threading.Thread] = None
        self._monitor_thread: Optional[threading.Thread] = None

    # ------------------------------------------------------------------
    # Propriedades e callbacks
    # ------------------------------------------------------------------

    @property
    def bound_port(self) -> int:
        """Porta TCP efetivamente vinculada pelo servidor."""
        return self._bound_port

    @property
    def local_addresses(self) -> tuple[str, ...]:
        """Endereços IPv4 locais detectados na inicialização."""
        return tuple(self._local_addresses)

    @property
    def client_address(self) -> Optional[tuple[str, int]]:
        """Endereço `(ip, porta)` do cliente Android conectado atualmente."""
        with self._state_lock:
            return self._client_addr

    def set_watchdog_callback(self, callback: Optional[Callable[[str], None]]) -> None:
        """Atualiza o callback acionado imediatamente em estouro do watchdog."""
        with self._state_lock:
            self._on_watchdog_timeout = callback

    def set_disconnect_callback(self, callback: Optional[Callable[[str], None]]) -> None:
        """Atualiza o callback acionado em queda inesperada do socket."""
        with self._state_lock:
            self._on_disconnect = callback

    def set_metrics_callback(self, callback: Optional[Callable[[dict[str, Any]], None]]) -> None:
        """Atualiza callback leve acionado em cada envio TX e recepção RX (TEL/ACK)."""
        with self._state_lock:
            self._on_link_metric = callback

    def set_manual_override_callback(self, callback: Optional[Callable[[str], None]]) -> None:
        """Atualiza callback acionado imediatamente ao receber sinal de override/Pause do RC-N2."""
        with self._state_lock:
            self._on_manual_override = callback

    def get_metrics_snapshot(self) -> dict[str, Any]:
        """Retorna instantâneo thread-safe das métricas de temporização do link TCP."""
        with self._state_lock:
            return {
                "tx_cmd_ts": self._last_tx_wall,
                "dt_tx_ms": self._last_dt_tx_ms,
                "rx_tel_ts": self._last_rx_wall,
                "dt_rx_ms": self._last_dt_rx_ms,
                "rtt_est_ms": self._last_rtt_est_ms,
                "total_tx_pc": self._total_tx_pc,
                "total_rx_pc": self._total_rx_pc,
            }

    def get_recent_metrics(self, limit: Optional[int] = None) -> list[dict[str, Any]]:
        """Retorna cópia do buffer circular de eventos de métrica TX/RX."""
        with self._state_lock:
            items = list(self._metrics_buffer)
        if limit is not None and limit >= 0:
            return items[-limit:]
        return items

    # ------------------------------------------------------------------
    # Ciclo de vida do servidor
    # ------------------------------------------------------------------

    def start(self) -> bool:
        """Abre o socket TCP servidor e inicia threads de aceite e monitoramento."""
        with self._state_lock:
            if self._server_socket is not None:
                return True

            self._stop_event.clear()
            srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            try:
                srv.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            except OSError:
                pass
            srv.settimeout(0.2)
            try:
                srv.bind((self._config.host, self._config.port))
                srv.listen(1)
            except OSError as exc:
                srv.close()
                self._connection_state = ConnectionState.ERROR
                logger.error(
                    "Falha ao iniciar servidor TCP em %s:%d: %s",
                    self._config.host,
                    self._config.port,
                    exc,
                )
                return False

            self._server_socket = srv
            self._bound_port = int(srv.getsockname()[1])
            self._local_addresses = get_local_ipv4_addresses()
            self._connection_state = ConnectionState.LISTENING
            self._watchdog_triggered = False

        self._announce_listening_endpoints()

        self._accept_thread = threading.Thread(
            target=self._accept_loop,
            name="DroneTCPServer-Accept",
            daemon=True,
        )
        self._monitor_thread = threading.Thread(
            target=self._monitor_loop,
            name="DroneTCPServer-Monitor",
            daemon=True,
        )
        self._accept_thread.start()
        self._monitor_thread.start()
        return True

    def stop(self) -> None:
        """Encerra servidor, desconecta cliente ativo e aguarda threads."""
        self._stop_event.set()
        self._close_client_socket(notify=False, reason="server_stop")

        with self._state_lock:
            srv = self._server_socket
            self._server_socket = None
            self._connection_state = ConnectionState.DISCONNECTED

        if srv is not None:
            try:
                srv.close()
            except OSError:
                pass

        for thread in (self._accept_thread, self._recv_thread, self._monitor_thread):
            if thread is not None and thread.is_alive() and thread is not threading.current_thread():
                thread.join(timeout=1.5)

        logger.info("Servidor TCP encerrado.")

    def wait_for_client(self, timeout_s: Optional[float] = None) -> bool:
        """Bloqueia até que um cliente conecte e envie telemetria, ou até `timeout_s`."""
        limit = self._config.connect_timeout_s if timeout_s is None else float(timeout_s)
        deadline = time.monotonic() + max(0.0, limit)
        while time.monotonic() < deadline and not self._stop_event.is_set():
            if self.is_communication_healthy():
                return True
            time.sleep(0.02)
        return self.is_communication_healthy()

    # ------------------------------------------------------------------
    # Consultas de estado, telemetria e vídeo
    # ------------------------------------------------------------------

    def get_connection_state(self) -> ConnectionState:
        """Retorna o estado atual da conexão TCP."""
        with self._state_lock:
            return self._connection_state

    def is_client_connected(self) -> bool:
        """Indica se há um socket TCP de cliente aberto."""
        with self._state_lock:
            return self._client_socket is not None and self._connection_state in (
                ConnectionState.CONNECTED,
                ConnectionState.TIMEOUT,
            )

    def is_communication_healthy(self) -> bool:
        """Indica se há cliente conectado e telemetria recente dentro do watchdog."""
        with self._state_lock:
            if self._client_socket is None or self._watchdog_triggered:
                return False
            if self._last_telemetry_monotonic is None or not self._had_telemetry:
                return False
            age = time.monotonic() - self._last_telemetry_monotonic
            return age <= self._config.watchdog_timeout_s

    def get_telemetry_age_s(self) -> Optional[float]:
        """Retorna o tempo (s) desde o último pacote de telemetria recebido."""
        with self._state_lock:
            if self._last_telemetry_monotonic is None or not self._had_telemetry:
                return None
            return max(0.0, time.monotonic() - self._last_telemetry_monotonic)

    def get_telemetry(self) -> Optional[Telemetry]:
        """Retorna a última telemetria recebida do app Android."""
        with self._state_lock:
            return self._latest_telemetry

    def get_latest_frame(self) -> Optional[CameraFrame]:
        """Retorna o último frame JPEG decodificado recebido do app Android."""
        with self._state_lock:
            return self._latest_frame

    def get_last_ack(self) -> Optional[dict[str, Any]]:
        """Retorna a última mensagem `ack` recebida do app Android."""
        with self._state_lock:
            return dict(self._last_ack) if self._last_ack is not None else None

    # ------------------------------------------------------------------
    # Envio de comandos (PC -> Android)
    # ------------------------------------------------------------------

    def send_command(self, command_payload: Mapping[str, Any]) -> bool:
        """Envia comando JSON (`MsgType.CMD`) pelo canal binário multiplexado."""
        return self._send_json(MsgType.CMD, command_payload)

    def send_heartbeat(self) -> bool:
        """Envia heartbeat (`MsgType.ACK_HB`) ao aplicativo Android."""
        return self._send_json(MsgType.ACK_HB, build_heartbeat_message(sender="pc"))

    def _send_json(self, msg_type: MsgType, payload: Mapping[str, Any]) -> bool:
        with self._state_lock:
            sock = self._client_socket
            if sock is None:
                return False
            self._seq_counter = (self._seq_counter + 1) & 0xFFFF
            seq = self._seq_counter

        try:
            raw = encode_json_packet(msg_type, payload, seq=seq)
        except ProtocolError as exc:
            logger.error("Erro ao codificar pacote %s: %s", msg_type.name, exc)
            return False

        with self._send_lock:
            try:
                sock.sendall(raw)
                self._consecutive_send_timeouts = 0
            except socket.timeout as exc:
                self._consecutive_send_timeouts += 1
                logger.warning(
                    "Timeout ao enviar pacote %s via TCP (%d/3): %s",
                    msg_type.name,
                    self._consecutive_send_timeouts,
                    exc,
                )
                if self._consecutive_send_timeouts >= 3:
                    self._close_client_socket(
                        notify=True,
                        reason=f"send_timeout: {exc}",
                        expected_sock=sock,
                    )
                return False
            except OSError as exc:
                logger.warning("Falha ao enviar pacote %s via TCP: %s", msg_type.name, exc)
                self._close_client_socket(
                    notify=True,
                    reason=f"send_error: {exc}",
                    expected_sock=sock,
                )
                return False

        self._record_tx_metric(msg_type=msg_type, seq=seq)
        return True

    # ------------------------------------------------------------------
    # Loops internos (threads)
    # ------------------------------------------------------------------

    def _announce_listening_endpoints(self) -> None:
        host_display = self._config.host
        lines = [
            "======================================================================",
            f"[DroneTCPServer] Servidor TCP ativo em {host_display}:{self._bound_port}",
            f"[DroneTCPServer] Watchdog configurado: {self._config.watchdog_timeout_s:.2f} s",
            "[DroneTCPServer] Endereços para conectar o app Android (Wi-Fi / Hotspot):",
        ]
        if host_display not in ("0.0.0.0", ""):
            lines.append(f"  -> {host_display}:{self._bound_port}")
        else:
            for ip in self._local_addresses:
                tag = " (loopback local)" if ip == "127.0.0.1" else " (rede local / Hotspot Wi-Fi)"
                lines.append(f"  -> {ip}:{self._bound_port}{tag}")
        lines.append("======================================================================")
        banner = "\n".join(lines)

        logger.info("\n%s", banner)
        if self._announce_console and sys.stdout is not None:
            print(banner, flush=True)

    def _accept_loop(self) -> None:
        while not self._stop_event.is_set():
            with self._state_lock:
                srv = self._server_socket
            if srv is None:
                break

            try:
                client_sock, addr = srv.accept()
            except socket.timeout:
                continue
            except OSError:
                if not self._stop_event.is_set():
                    logger.debug("Socket servidor encerrado durante accept().")
                break

            client_sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            client_sock.setsockopt(socket.SOL_SOCKET, socket.SO_KEEPALIVE, 1)
            client_sock.settimeout(0.5)

            # Encerra cliente anterior se houver reconexão
            self._close_client_socket(notify=False, reason="replaced_by_new_client")

            now_mono = time.monotonic()
            with self._state_lock:
                self._client_socket = client_sock
                self._client_addr = (str(addr[0]), int(addr[1]))
                self._connection_state = ConnectionState.CONNECTED
                self._last_telemetry_monotonic = now_mono
                self._next_heartbeat_monotonic = now_mono
                self._consecutive_send_timeouts = 0
                self._watchdog_triggered = False
                self._had_telemetry = False
                self._manual_override_reported = False
                self._last_tx_mono = None
                self._last_tx_wall = None
                self._last_dt_tx_ms = None
                self._last_rx_mono = None
                self._last_rx_wall = None
                self._last_dt_rx_ms = None
                self._last_rtt_est_ms = None
                self._total_tx_pc = 0
                self._total_rx_pc = 0
                self._metrics_buffer.clear()

            logger.info("Cliente Android conectado via TCP: %s:%d", addr[0], addr[1])
            if self._announce_console and sys.stdout is not None:
                print(
                    f"[DroneTCPServer] Cliente Android conectado: {addr[0]}:{addr[1]}",
                    flush=True,
                )

            self._recv_thread = threading.Thread(
                target=self._recv_loop,
                args=(client_sock, (str(addr[0]), int(addr[1]))),
                name="DroneTCPServer-Recv",
                daemon=True,
            )
            self._recv_thread.start()

    def _recv_loop(self, client_sock: socket.socket, addr: tuple[str, int]) -> None:
        decoder = StreamDecoder()
        try:
            while not self._stop_event.is_set():
                try:
                    chunk = client_sock.recv(65536)
                except socket.timeout:
                    continue
                except OSError as exc:
                    if not self._stop_event.is_set():
                        logger.warning("Conexão TCP encerrada com erro (%s:%d): %s", addr[0], addr[1], exc)
                    self._close_client_socket(
                        notify=True,
                        reason=f"recv_error: {exc}",
                        expected_sock=client_sock,
                    )
                    return

                if not chunk:
                    logger.warning("Cliente Android desconectou (%s:%d).", addr[0], addr[1])
                    self._close_client_socket(
                        notify=True,
                        reason="client_closed_connection",
                        expected_sock=client_sock,
                    )
                    return

                # Drena imediatamente quaisquer bytes extras já enfileirados no buffer do SO
                # para evitar acúmulo/atraso de amostras antigas de telemetria
                chunks = [chunk]
                drained_bytes = len(chunk)
                while drained_bytes < 1024 * 1024 and not self._stop_event.is_set():
                    try:
                        readable, _, _ = select.select([client_sock], [], [], 0.0)
                    except (OSError, ValueError):
                        break
                    if not readable:
                        break
                    try:
                        extra = client_sock.recv(65536)
                    except (BlockingIOError, socket.timeout):
                        break
                    except OSError:
                        break
                    if not extra:
                        break
                    chunks.append(extra)
                    drained_bytes += len(extra)

                batch = chunks[0] if len(chunks) == 1 else b"".join(chunks)

                try:
                    packets = decoder.feed(batch)
                except ProtocolError as exc:
                    logger.error("Erro de protocolo do cliente %s:%d: %s", addr[0], addr[1], exc)
                    self._close_client_socket(
                        notify=True,
                        reason=f"protocol_error: {exc}",
                        expected_sock=client_sock,
                    )
                    return

                for packet in packets:
                    self._handle_packet(packet)
        finally:
            decoder.clear()

    def _handle_packet(self, packet: Packet) -> None:
        if packet.msg_type is MsgType.TEL:
            try:
                data = decode_json_payload(packet.payload)
                telemetry = parse_telemetry_dict(data)
            except ProtocolError as exc:
                logger.warning("Pacote TEL descartado: %s", exc)
                return

            # Usa o relógio de recepção do PC no campo `timestamp` para imunizar o
            # SafetySupervisor contra dessincronismo (clock skew) entre Android e PC.
            now_mono = time.monotonic()
            now_wall = time.time()
            local_telemetry = replace(telemetry, timestamp=now_wall)
            override_cb: Optional[Callable[[str], None]] = None
            override_reason: Optional[str] = None
            with self._state_lock:
                self._latest_telemetry = local_telemetry
                self._last_telemetry_monotonic = now_mono
                self._had_telemetry = True
                if self._watchdog_triggered:
                    logger.info("Telemetria restabelecida; watchdog normalizado.")
                self._watchdog_triggered = False
                self._connection_state = ConnectionState.CONNECTED

                if local_telemetry.manual_override:
                    if not self._manual_override_reported:
                        self._manual_override_reported = True
                        override_cb = self._on_manual_override
                        override_reason = local_telemetry.manual_override_reason or "rc_pause_pressed"
                else:
                    self._manual_override_reported = False

            self._record_rx_metric(msg_type=packet.msg_type, seq=packet.seq, now_mono=now_mono, now_wall=now_wall)

            if override_cb is not None and override_reason is not None:
                try:
                    override_cb(override_reason)
                except Exception:
                    logger.exception("Erro no callback de override manual (TEL).")

        elif packet.msg_type is MsgType.IMG:
            try:
                ts, jpeg_bytes = decode_image_payload(packet.payload)
            except ProtocolError as exc:
                logger.warning("Pacote IMG descartado: %s", exc)
                return

            arr = np.frombuffer(jpeg_bytes, dtype=np.uint8)
            image = cv2.imdecode(arr, cv2.IMREAD_COLOR)
            if image is None:
                logger.warning("Falha ao decodificar frame JPEG (%d bytes).", len(jpeg_bytes))
                return

            height, width = image.shape[:2]
            with self._state_lock:
                self._frame_counter += 1
                self._latest_frame = CameraFrame(
                    image=image,
                    timestamp=ts,
                    width=int(width),
                    height=int(height),
                    frame_id=self._frame_counter,
                )

        elif packet.msg_type is MsgType.ACK_HB:
            try:
                data = decode_json_payload(packet.payload)
            except ProtocolError as exc:
                logger.warning("Pacote ACK/HB descartado: %s", exc)
                return

            msg_kind = data.get("type")
            now_mono = time.monotonic()
            now_wall = time.time()
            if msg_kind in ("ack", "heartbeat"):
                ack_override_cb: Optional[Callable[[str], None]] = None
                ack_override_reason: Optional[str] = None
                with self._state_lock:
                    self._last_telemetry_monotonic = now_mono
                    if self._latest_telemetry is not None and self._had_telemetry:
                        self._latest_telemetry = replace(self._latest_telemetry, timestamp=now_wall)
                    if self._watchdog_triggered:
                        logger.info("Comunicação restabelecida via %s; watchdog normalizado.", msg_kind)
                    self._watchdog_triggered = False
                    self._connection_state = ConnectionState.CONNECTED
                    if msg_kind == "ack":
                        self._last_ack = data
                        cmd_type = str(data.get("command_type", "")).lower()
                        detail = str(data.get("detail", ""))
                        if cmd_type == "manual_override" or "rc_pause_pressed" in detail.lower():
                            if self._latest_telemetry is not None:
                                self._latest_telemetry = replace(
                                    self._latest_telemetry,
                                    manual_override=True,
                                    manual_override_reason=detail or "rc_pause_pressed",
                                    virtual_stick_enabled=False,
                                )
                            if not self._manual_override_reported:
                                self._manual_override_reported = True
                                ack_override_cb = self._on_manual_override
                                ack_override_reason = detail or "rc_pause_pressed"

                if msg_kind == "ack":
                    logger.debug("ACK recebido: %s", data)
                else:
                    logger.debug("Heartbeat recebido do Android (ts=%.3f).", data["timestamp"])

                self._record_rx_metric(
                    msg_type=packet.msg_type,
                    seq=packet.seq,
                    now_mono=now_mono,
                    now_wall=now_wall,
                )

                if ack_override_cb is not None and ack_override_reason is not None:
                    try:
                        ack_override_cb(ack_override_reason)
                    except Exception:
                        logger.exception("Erro no callback de override manual (ACK).")

    def _record_tx_metric(self, *, msg_type: MsgType, seq: int) -> None:
        now_mono = time.monotonic()
        now_wall = time.time()
        with self._state_lock:
            dt_tx_ms = (
                (now_mono - self._last_tx_mono) * 1000.0
                if self._last_tx_mono is not None
                else None
            )
            self._last_tx_mono = now_mono
            self._last_tx_wall = now_wall
            self._last_dt_tx_ms = dt_tx_ms
            self._total_tx_pc += 1
            event: dict[str, Any] = {
                "direction": "tx",
                "msg_type": msg_type.name,
                "seq": int(seq),
                "tx_cmd_ts": now_wall,
                "dt_tx_ms": dt_tx_ms,
                "rx_tel_ts": self._last_rx_wall,
                "dt_rx_ms": self._last_dt_rx_ms,
                "rtt_est_ms": self._last_rtt_est_ms,
                "total_tx_pc": self._total_tx_pc,
                "total_rx_pc": self._total_rx_pc,
            }
            self._metrics_buffer.append(event)
            cb = self._on_link_metric

        if cb is not None:
            try:
                cb(dict(event))
            except Exception:
                logger.exception("Erro no callback de métricas TX.")

    def _record_rx_metric(
        self,
        *,
        msg_type: MsgType,
        seq: int,
        now_mono: float,
        now_wall: float,
    ) -> None:
        with self._state_lock:
            dt_rx_ms = (
                (now_mono - self._last_rx_mono) * 1000.0
                if self._last_rx_mono is not None
                else None
            )
            rtt_est_ms = (
                max(0.0, (now_mono - self._last_tx_mono) * 1000.0)
                if self._last_tx_mono is not None
                else None
            )
            self._last_rx_mono = now_mono
            self._last_rx_wall = now_wall
            self._last_dt_rx_ms = dt_rx_ms
            self._last_rtt_est_ms = rtt_est_ms
            self._total_rx_pc += 1
            event: dict[str, Any] = {
                "direction": "rx",
                "msg_type": msg_type.name,
                "seq": int(seq),
                "tx_cmd_ts": self._last_tx_wall,
                "dt_tx_ms": self._last_dt_tx_ms,
                "rx_tel_ts": now_wall,
                "dt_rx_ms": dt_rx_ms,
                "rtt_est_ms": rtt_est_ms,
                "total_tx_pc": self._total_tx_pc,
                "total_rx_pc": self._total_rx_pc,
            }
            self._metrics_buffer.append(event)
            cb = self._on_link_metric

        if cb is not None:
            try:
                cb(dict(event))
            except Exception:
                logger.exception("Erro no callback de métricas RX.")

    def _monitor_loop(self) -> None:
        hb_interval = float(self._config.heartbeat_interval_s)
        while not self._stop_event.is_set():
            now_mono = time.monotonic()
            watchdog_cb: Optional[Callable[[str], None]] = None
            watchdog_reason: Optional[str] = None
            should_send_hb = False
            wait_s = 0.02

            with self._state_lock:
                if self._client_socket is not None:
                    # Agenda heartbeat em taxa fixa (sem deriva acumulada por quantização do timer)
                    if now_mono >= self._next_heartbeat_monotonic:
                        next_due = self._next_heartbeat_monotonic + hb_interval
                        if next_due <= now_mono:
                            next_due = now_mono + hb_interval
                        self._next_heartbeat_monotonic = next_due
                        should_send_hb = True

                    time_to_hb = max(0.005, self._next_heartbeat_monotonic - now_mono)
                    wait_s = min(0.02, time_to_hb)

                    # Verifica estouro do watchdog de telemetria
                    if (
                        self._last_telemetry_monotonic is not None
                        and not self._watchdog_triggered
                        and (now_mono - self._last_telemetry_monotonic) > self._config.watchdog_timeout_s
                    ):
                        elapsed = now_mono - self._last_telemetry_monotonic
                        self._watchdog_triggered = True
                        self._connection_state = ConnectionState.TIMEOUT
                        watchdog_cb = self._on_watchdog_timeout
                        watchdog_reason = (
                            f"Watchdog disparado: sem telemetria há {elapsed:.3f} s "
                            f"(limite {self._config.watchdog_timeout_s:.2f} s)."
                        )

            if should_send_hb:
                self.send_heartbeat()

            if watchdog_reason is not None:
                logger.error(watchdog_reason)
                if watchdog_cb is not None:
                    try:
                        watchdog_cb(watchdog_reason)
                    except Exception:
                        logger.exception("Erro no callback de watchdog.")

            self._stop_event.wait(wait_s)

    def _close_client_socket(
        self,
        notify: bool,
        reason: str,
        expected_sock: Optional[socket.socket] = None,
    ) -> None:
        disconnect_cb: Optional[Callable[[str], None]] = None
        watchdog_cb: Optional[Callable[[str], None]] = None
        sock_to_close: Optional[socket.socket] = None

        with self._state_lock:
            if expected_sock is not None and self._client_socket is not expected_sock:
                return
            sock_to_close = self._client_socket
            if sock_to_close is None:
                return
            self._client_socket = None
            self._client_addr = None
            self._last_telemetry_monotonic = None
            self._had_telemetry = False
            self._watchdog_triggered = False
            self._connection_state = (
                ConnectionState.LISTENING
                if self._server_socket is not None and not self._stop_event.is_set()
                else ConnectionState.DISCONNECTED
            )
            if notify:
                disconnect_cb = self._on_disconnect
                watchdog_cb = self._on_watchdog_timeout

        try:
            sock_to_close.shutdown(socket.SHUT_RDWR)
        except OSError:
            pass
        try:
            sock_to_close.close()
        except OSError:
            pass

        if notify:
            msg = f"Conexão TCP com app Android perdida ({reason})."
            if disconnect_cb is not None:
                try:
                    disconnect_cb(msg)
                except Exception:
                    logger.exception("Erro no callback de desconexão.")
            elif watchdog_cb is not None:
                try:
                    watchdog_cb(msg)
                except Exception:
                    logger.exception("Erro no callback de watchdog na desconexão.")
