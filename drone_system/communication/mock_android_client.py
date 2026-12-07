"""Simulador standalone do aplicativo Android (ponte TCP/JSON/JPEG para testes em rede).

Permite validar toda a comunicação PC <-> Android tanto em loopback (`127.0.0.1`,
dois terminais locais) quanto via rede Wi-Fi / Hotspot real entre dois dispositivos.

Uso em linha de comando:
    .venv\\Scripts\\python.exe -m communication.mock_android_client --host 127.0.0.1 --port 5000
    .venv\\Scripts\\python.exe communication/mock_android_client.py --host 192.168.137.1 --port 5000
"""

from __future__ import annotations

import argparse
import logging
import math
from pathlib import Path
import socket
import sys
import threading
import time
from typing import Any, Optional

import cv2
import numpy as np

# Garante importação correta quando executado diretamente como script
_PROJECT_ROOT = Path(__file__).resolve().parent.parent
if str(_PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(_PROJECT_ROOT))

from communication.protocol import (  # noqa: E402
    MsgType,
    Packet,
    ProtocolError,
    StreamDecoder,
    build_ack_message,
    build_telemetry_message,
    decode_json_payload,
    encode_image_packet,
    encode_json_packet,
)
from core.models import FlightState, Telemetry  # noqa: E402

logger = logging.getLogger(__name__)


class MockAndroidClient:
    """Cliente TCP que emula o app Android conectado ao DJI Mobile SDK v5."""

    def __init__(
        self,
        host: str = "127.0.0.1",
        port: int = 5000,
        telemetry_hz: float = 15.0,
        video_hz: float = 10.0,
        frame_width: int = 640,
        frame_height: int = 360,
        with_balloons: bool = True,
        pc_watchdog_timeout_s: float = 0.5,
        initial_battery_pct: float = 100.0,
        drop_telemetry_after_s: Optional[float] = None,
    ) -> None:
        self._host = host
        self._port = int(port)
        self._telemetry_hz = max(1.0, float(telemetry_hz))
        self._video_hz = max(0.0, float(video_hz))
        self._frame_width = int(frame_width)
        self._frame_height = int(frame_height)
        self._with_balloons = bool(with_balloons)
        self._pc_watchdog_timeout_s = max(0.1, float(pc_watchdog_timeout_s))
        self._drop_telemetry_after_s = drop_telemetry_after_s

        self._sock: Optional[socket.socket] = None
        self._stop_event = threading.Event()
        self._telemetry_paused = threading.Event()
        self._lock = threading.RLock()
        self._send_lock = threading.Lock()

        # Estado cinemático simulado da aeronave
        self._x = 0.0
        self._y = 0.0
        self._z = 0.0
        self._vx = 0.0
        self._vy = 0.0
        self._vz = 0.0
        self._yaw = 0.0
        self._cmd_vx = 0.0
        self._cmd_vy = 0.0
        self._cmd_vz = 0.0
        self._cmd_yaw_rate = 0.0
        self._target_altitude_m = 1.80
        self._landing_max_vz = 0.50
        self._battery_pct = float(initial_battery_pct)
        self._flight_state = FlightState.IDLE
        self._position_valid = True

        self._seq = 0
        self._started_monotonic: float = 0.0
        self._last_pc_msg_monotonic: float = 0.0
        self._received_commands: list[dict[str, Any]] = []

        self._recv_thread: Optional[threading.Thread] = None
        self._tx_thread: Optional[threading.Thread] = None

    # ------------------------------------------------------------------
    # Ciclo de vida
    # ------------------------------------------------------------------

    def connect(self, timeout_s: float = 5.0) -> bool:
        """Conecta ao servidor TCP do PC e inicia threads de envio/recepção."""
        sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        sock.settimeout(timeout_s)
        try:
            sock.connect((self._host, self._port))
        except OSError as exc:
            sock.close()
            logger.error("Falha ao conectar em %s:%d: %s", self._host, self._port, exc)
            return False

        sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        sock.settimeout(0.2)

        now_mono = time.monotonic()
        with self._lock:
            self._sock = sock
            self._stop_event.clear()
            self._started_monotonic = now_mono
            self._last_pc_msg_monotonic = now_mono

        self._recv_thread = threading.Thread(
            target=self._recv_loop,
            name="MockAndroidClient-Recv",
            daemon=True,
        )
        self._tx_thread = threading.Thread(
            target=self._tx_loop,
            name="MockAndroidClient-Tx",
            daemon=True,
        )
        self._recv_thread.start()
        self._tx_thread.start()
        logger.info("MockAndroidClient conectado a %s:%d", self._host, self._port)
        return True

    def disconnect(self) -> None:
        """Encerra threads e fecha o socket TCP."""
        self._stop_event.set()
        with self._lock:
            sock = self._sock
            self._sock = None

        if sock is not None:
            try:
                sock.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
            try:
                sock.close()
            except OSError:
                pass

        for thread in (self._recv_thread, self._tx_thread):
            if thread is not None and thread.is_alive() and thread is not threading.current_thread():
                thread.join(timeout=1.5)

    def is_connected(self) -> bool:
        """Indica se o cliente mantém conexão ativa."""
        with self._lock:
            return self._sock is not None and not self._stop_event.is_set()

    # ------------------------------------------------------------------
    # Controles auxiliares para testes / injeção de falhas
    # ------------------------------------------------------------------

    def pause_telemetry(self) -> None:
        """Interrompe envio de telemetria (útil para testar watchdog no PC)."""
        self._telemetry_paused.set()

    def resume_telemetry(self) -> None:
        """Retoma envio de telemetria."""
        self._telemetry_paused.clear()

    def get_received_commands(self) -> list[dict[str, Any]]:
        """Retorna cópia da lista de comandos recebidos do PC."""
        with self._lock:
            return list(self._received_commands)

    def get_state_snapshot(self) -> Telemetry:
        """Retorna uma amostra do estado interno atual do cliente simulado."""
        with self._lock:
            return Telemetry(
                x=self._x,
                y=self._y,
                z=self._z,
                vx=self._vx,
                vy=self._vy,
                vz=self._vz,
                roll=0.0,
                pitch=0.0,
                yaw=self._yaw,
                battery_pct=self._battery_pct,
                flight_state=self._flight_state,
                timestamp=time.time(),
                position_valid=self._position_valid,
            )

    # ------------------------------------------------------------------
    # Loops internos
    # ------------------------------------------------------------------

    def _recv_loop(self) -> None:
        decoder = StreamDecoder()
        while not self._stop_event.is_set():
            with self._lock:
                sock = self._sock
            if sock is None:
                break

            try:
                chunk = sock.recv(65536)
            except socket.timeout:
                continue
            except OSError:
                break

            if not chunk:
                logger.info("Servidor PC fechou a conexão TCP.")
                self._stop_event.set()
                break

            try:
                packets = decoder.feed(chunk)
            except ProtocolError as exc:
                logger.error("Erro de protocolo recebido do PC: %s", exc)
                self._stop_event.set()
                break

            for packet in packets:
                self._handle_packet(packet)

    def _handle_packet(self, packet: Packet) -> None:
        try:
            data = decode_json_payload(packet.payload)
        except ProtocolError as exc:
            logger.warning("Pacote do PC descartado: %s", exc)
            return

        now_mono = time.monotonic()
        with self._lock:
            self._last_pc_msg_monotonic = now_mono

        if packet.msg_type is MsgType.ACK_HB:
            return

        if packet.msg_type is not MsgType.CMD:
            return

        cmd_type = str(data.get("type", ""))
        with self._lock:
            self._received_commands.append(dict(data))

            if cmd_type == "takeoff":
                self._target_altitude_m = float(data.get("target_altitude_m", 1.80))
                self._cmd_vx = 0.0
                self._cmd_vy = 0.0
                self._cmd_vz = 0.0
                self._cmd_yaw_rate = 0.0
                self._flight_state = FlightState.TAKING_OFF
            elif cmd_type == "velocity":
                if self._flight_state in (FlightState.FLYING, FlightState.HOVERING):
                    self._cmd_vx = float(data.get("vx", 0.0))
                    self._cmd_vy = float(data.get("vy", 0.0))
                    self._cmd_vz = float(data.get("vz", 0.0))
                    self._cmd_yaw_rate = float(data.get("yaw_rate", 0.0))
                    self._flight_state = FlightState.FLYING
            elif cmd_type == "emergency_hover":
                self._cmd_vx = 0.0
                self._cmd_vy = 0.0
                self._cmd_vz = 0.0
                self._cmd_yaw_rate = 0.0
                self._vx = 0.0
                self._vy = 0.0
                self._vz = 0.0
                self._flight_state = FlightState.HOVERING
            elif cmd_type == "land":
                self._landing_max_vz = max(0.05, float(data.get("max_vz_mps", 0.50)))
                self._cmd_vx = 0.0
                self._cmd_vy = 0.0
                self._cmd_vz = -min(0.35, self._landing_max_vz)
                self._cmd_yaw_rate = 0.0
                self._flight_state = FlightState.LANDING
            elif cmd_type == "return_to_home":
                self._flight_state = FlightState.FLYING

        if cmd_type in ("takeoff", "emergency_hover", "land", "return_to_home"):
            self._send_raw(
                encode_json_packet(
                    MsgType.ACK_HB,
                    build_ack_message(command_type=cmd_type, ok=True, ref_seq=packet.seq),
                    seq=self._next_seq(),
                )
            )

    def _tx_loop(self) -> None:
        tel_period = 1.0 / self._telemetry_hz
        vid_period = (1.0 / self._video_hz) if self._video_hz > 0.0 else float("inf")

        last_step = time.monotonic()
        last_tel_tx = 0.0
        last_vid_tx = 0.0

        while not self._stop_event.is_set():
            now_mono = time.monotonic()
            dt = max(0.0, min(0.2, now_mono - last_step))
            last_step = now_mono

            self._step_kinematics(dt, now_mono)

            if (
                self._drop_telemetry_after_s is not None
                and (now_mono - self._started_monotonic) >= self._drop_telemetry_after_s
            ):
                self._telemetry_paused.set()

            if not self._telemetry_paused.is_set() and (now_mono - last_tel_tx) >= tel_period:
                last_tel_tx = now_mono
                tel = self.get_state_snapshot()
                packet = encode_json_packet(
                    MsgType.TEL,
                    build_telemetry_message(tel),
                    seq=self._next_seq(),
                )
                if not self._send_raw(packet):
                    break

            if (
                not self._telemetry_paused.is_set()
                and self._video_hz > 0.0
                and (now_mono - last_vid_tx) >= vid_period
            ):
                last_vid_tx = now_mono
                jpeg_bytes = self._render_synthetic_jpeg()
                if jpeg_bytes is not None:
                    img_pkt = encode_image_packet(
                        jpeg_bytes=jpeg_bytes,
                        timestamp=time.time(),
                        seq=self._next_seq(),
                    )
                    if not self._send_raw(img_pkt):
                        break

            self._stop_event.wait(0.01)

    def _step_kinematics(self, dt: float, now_mono: float) -> None:
        with self._lock:
            # Failsafe lado Android: sem mensagem do PC, para de comandar e paira
            if (
                self._flight_state is FlightState.FLYING
                and (now_mono - self._last_pc_msg_monotonic) > self._pc_watchdog_timeout_s
            ):
                self._cmd_vx = 0.0
                self._cmd_vy = 0.0
                self._cmd_vz = 0.0
                self._cmd_yaw_rate = 0.0
                self._flight_state = FlightState.HOVERING

            if self._flight_state is FlightState.TAKING_OFF:
                err_z = self._target_altitude_m - self._z
                if abs(err_z) <= 0.03:
                    self._z = self._target_altitude_m
                    self._vz = 0.0
                    self._flight_state = FlightState.HOVERING
                else:
                    self._vz = max(-0.4, min(0.6, err_z * 1.5))
                    self._z = max(0.0, self._z + self._vz * dt)
                self._vx = 0.0
                self._vy = 0.0

            elif self._flight_state in (FlightState.FLYING, FlightState.HOVERING):
                self._vx = self._cmd_vx
                self._vy = self._cmd_vy
                self._vz = self._cmd_vz
                self._x += self._vx * dt
                self._y += self._vy * dt
                self._z = max(0.0, self._z + self._vz * dt)
                self._yaw = (self._yaw + self._cmd_yaw_rate * dt + math.pi) % (2.0 * math.pi) - math.pi

            elif self._flight_state is FlightState.LANDING:
                self._vx = 0.0
                self._vy = 0.0
                self._vz = -min(0.35, self._landing_max_vz)
                self._z = max(0.0, self._z + self._vz * dt)
                if self._z <= 0.01:
                    self._z = 0.0
                    self._vz = 0.0
                    self._flight_state = FlightState.LANDED

            # Dreno suave de bateria enquanto voando (~1% a cada 12 s)
            if self._flight_state in (
                FlightState.TAKING_OFF,
                FlightState.FLYING,
                FlightState.HOVERING,
                FlightState.LANDING,
            ):
                self._battery_pct = max(0.0, self._battery_pct - (dt / 12.0))

    def _render_synthetic_jpeg(self) -> Optional[bytes]:
        frame = np.full((self._frame_height, self._frame_width, 3), 235, dtype=np.uint8)
        # Piso cinza claro para referência visual
        horizon_y = int(self._frame_height * 0.68)
        frame[horizon_y:, :] = (200, 200, 200)

        if self._with_balloons:
            # Desenha um balão vermelho (alvo) e um verde (não-alvo) em posições fixas de teste
            cx_red = int(self._frame_width * 0.45)
            cy_red = int(self._frame_height * 0.45)
            cv2.circle(frame, (cx_red, cy_red), 38, (20, 20, 220), -1)

            cx_green = int(self._frame_width * 0.72)
            cy_green = int(self._frame_height * 0.48)
            cv2.circle(frame, (cx_green, cy_green), 30, (40, 190, 40), -1)

        with self._lock:
            hud = (
                f"MOCK ANDROID | {self._flight_state.value} | "
                f"pos=({self._x:.2f},{self._y:.2f},{self._z:.2f})m | bat={self._battery_pct:.0f}%"
            )
        cv2.putText(
            frame,
            hud,
            (10, 24),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.52,
            (30, 30, 30),
            1,
            cv2.LINE_AA,
        )

        ok, encoded = cv2.imencode(".jpg", frame, [int(cv2.IMWRITE_JPEG_QUALITY), 75])
        if not ok:
            return None
        return encoded.tobytes()

    def _next_seq(self) -> int:
        with self._lock:
            self._seq = (self._seq + 1) & 0xFFFF
            return self._seq

    def _send_raw(self, raw: bytes) -> bool:
        with self._lock:
            sock = self._sock
        if sock is None:
            return False
        with self._send_lock:
            try:
                sock.sendall(raw)
                return True
            except OSError as exc:
                logger.warning("Erro ao enviar pacote ao PC: %s", exc)
                self._stop_event.set()
                return False


def build_arg_parser() -> argparse.ArgumentParser:
    """Constrói parser de argumentos CLI do simulador Android."""
    parser = argparse.ArgumentParser(
        description="Simulador do aplicativo Android (ponte TCP/JSON/JPEG para o DJI Mini 4 Pro)."
    )
    parser.add_argument(
        "--host",
        type=str,
        default="127.0.0.1",
        help="Endereço IP do servidor TCP no PC (padrão: 127.0.0.1).",
    )
    parser.add_argument(
        "--port",
        type=int,
        default=5000,
        help="Porta TCP do servidor no PC (padrão: 5000).",
    )
    parser.add_argument(
        "--rate",
        type=float,
        default=15.0,
        help="Frequência de envio de telemetria em Hz (padrão: 15.0).",
    )
    parser.add_argument(
        "--video-rate",
        type=float,
        default=10.0,
        help="Frequência de envio de frames JPEG em Hz (0 desabilita vídeo; padrão: 10.0).",
    )
    parser.add_argument(
        "--width",
        type=int,
        default=640,
        help="Largura do frame JPEG simulado em pixels (padrão: 640).",
    )
    parser.add_argument(
        "--height",
        type=int,
        default=360,
        help="Altura do frame JPEG simulado em pixels (padrão: 360).",
    )
    parser.add_argument(
        "--no-balloons",
        action="store_true",
        help="Desabilita desenho de balões sintéticos no stream de vídeo.",
    )
    parser.add_argument(
        "--watchdog-timeout",
        type=float,
        default=0.5,
        help="Timeout de failsafe lado Android (s) sem receber comandos do PC (padrão: 0.5).",
    )
    parser.add_argument(
        "--battery",
        type=float,
        default=100.0,
        help="Nível inicial de bateria simulado em %% (padrão: 100.0).",
    )
    parser.add_argument(
        "--drop-after",
        type=float,
        default=None,
        help="Opcional: pausa o envio de telemetria após N segundos para testar o watchdog do PC.",
    )
    return parser


def main(argv: Optional[list[str]] = None) -> int:
    """Ponto de entrada CLI para rodar o simulador do app Android em terminal separado."""
    logging.basicConfig(
        level=logging.INFO,
        format="%(asctime)s [%(levelname)s] %(name)s: %(message)s",
    )
    args = build_arg_parser().parse_args(argv)

    client = MockAndroidClient(
        host=args.host,
        port=args.port,
        telemetry_hz=args.rate,
        video_hz=args.video_rate,
        frame_width=args.width,
        frame_height=args.height,
        with_balloons=not args.no_balloons,
        pc_watchdog_timeout_s=args.watchdog_timeout,
        initial_battery_pct=args.battery,
        drop_telemetry_after_s=args.drop_after,
    )

    print(
        f"[MockAndroidClient] Conectando ao PC em {args.host}:{args.port} "
        f"(tel={args.rate:.1f} Hz, vídeo={args.video_rate:.1f} Hz, {args.width}x{args.height})...",
        flush=True,
    )
    if not client.connect():
        print("[MockAndroidClient] Não foi possível conectar ao servidor TCP no PC.", flush=True)
        return 1

    print("[MockAndroidClient] Conectado! Pressione Ctrl+C para encerrar.", flush=True)
    try:
        while client.is_connected():
            time.sleep(0.2)
    except KeyboardInterrupt:
        print("\n[MockAndroidClient] Encerrando por solicitação do usuário...", flush=True)
    finally:
        client.disconnect()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
