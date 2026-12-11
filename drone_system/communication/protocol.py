"""Definição do protocolo binário multiplexado PC <-> Android (TCP / JSON / JPEG).

Formato do cabeçalho fixo de 9 bytes (big-endian, `struct "!2sBIH"`):
- Bytes 0..1 : Magic bytes `b"DR"` (0x44, 0x52)
- Byte  2    : `MsgType` (uint8):
    - `0x01` CMD    : comandos PC -> Android em JSON UTF-8
    - `0x02` TEL    : telemetria Android -> PC em JSON UTF-8
    - `0x03` IMG    : timestamp (float64 big-endian, 8 bytes) + bytes JPEG brutos
    - `0x04` ACK_HB : confirmações e heartbeats bidirecionais em JSON UTF-8
- Bytes 3..6 : `PayloadLen` (uint32) — tamanho do payload em bytes
- Bytes 7..8 : `Seq` (uint16) — número de sequência (0..65535)

Todas as mensagens JSON e pacotes de imagem carregam `timestamp` (Unix epoch em segundos).
"""

from __future__ import annotations

from dataclasses import dataclass
from enum import IntEnum
import json
import struct
import time
from typing import Any, Mapping, Optional

from core.models import FlightState, Telemetry

MAGIC_BYTES: bytes = b"DR"
HEADER_FORMAT: str = "!2sBIH"
HEADER_SIZE: int = struct.calcsize(HEADER_FORMAT)  # 9 bytes
IMAGE_TS_FORMAT: str = "!d"
IMAGE_TS_SIZE: int = struct.calcsize(IMAGE_TS_FORMAT)  # 8 bytes
MAX_PAYLOAD_SIZE: int = 10 * 1024 * 1024  # 10 MiB de proteção contra pacotes corrompidos


class ProtocolError(ValueError):
    """Erro de enquadramento, serialização ou desserialização do protocolo TCP."""


class MsgType(IntEnum):
    """Tipos de mensagem suportados pelo canal TCP multiplexado."""

    CMD = 0x01
    TEL = 0x02
    IMG = 0x03
    ACK_HB = 0x04


@dataclass(frozen=True)
class Packet:
    """Pacote enquadrado lido ou pronto para transmissão no stream TCP."""

    msg_type: MsgType
    seq: int
    payload: bytes


def encode_packet(msg_type: MsgType, payload: bytes, seq: int = 0) -> bytes:
    """Empacota `payload` com o cabeçalho binário de 9 bytes."""
    if not isinstance(payload, (bytes, bytearray, memoryview)):
        raise ProtocolError("Payload deve ser bytes-like.")
    payload_bytes = bytes(payload)
    if len(payload_bytes) > MAX_PAYLOAD_SIZE:
        raise ProtocolError(
            f"Payload ({len(payload_bytes)} bytes) excede o limite de {MAX_PAYLOAD_SIZE} bytes."
        )
    header = struct.pack(
        HEADER_FORMAT,
        MAGIC_BYTES,
        int(msg_type),
        len(payload_bytes),
        seq & 0xFFFF,
    )
    return header + payload_bytes


def encode_json_packet(
    msg_type: MsgType,
    data: Mapping[str, Any],
    seq: int = 0,
) -> bytes:
    """Serializa um dicionário JSON UTF-8 garantindo presença de `timestamp`."""
    if msg_type is MsgType.IMG:
        raise ProtocolError("Use encode_image_packet para mensagens MsgType.IMG.")
    payload_dict = dict(data)
    if "timestamp" not in payload_dict:
        payload_dict["timestamp"] = time.time()
    raw_json = json.dumps(payload_dict, separators=(",", ":"), ensure_ascii=False).encode("utf-8")
    return encode_packet(msg_type, raw_json, seq=seq)


def decode_json_payload(payload: bytes) -> dict[str, Any]:
    """Desserializa payload JSON UTF-8 e valida que a raiz é um objeto com `timestamp`."""
    try:
        obj = json.loads(payload.decode("utf-8"))
    except (UnicodeDecodeError, json.JSONDecodeError) as exc:
        raise ProtocolError(f"Payload JSON inválido: {exc}") from exc
    if not isinstance(obj, dict):
        raise ProtocolError("Payload JSON deve ser um objeto (dict).")
    if "timestamp" not in obj or not isinstance(obj["timestamp"], (int, float)):
        raise ProtocolError("Mensagem JSON sem campo numérico obrigatório 'timestamp'.")
    return obj


def encode_image_packet(
    jpeg_bytes: bytes,
    timestamp: Optional[float] = None,
    seq: int = 0,
) -> bytes:
    """Empacota frame JPEG com timestamp float64 big-endian de 8 bytes."""
    if not jpeg_bytes:
        raise ProtocolError("Frame JPEG vazio não pode ser empacotado.")
    ts = time.time() if timestamp is None else float(timestamp)
    payload = struct.pack(IMAGE_TS_FORMAT, ts) + bytes(jpeg_bytes)
    return encode_packet(MsgType.IMG, payload, seq=seq)


def decode_image_payload(payload: bytes) -> tuple[float, bytes]:
    """Extrai `(timestamp, jpeg_bytes)` de um payload `MsgType.IMG`."""
    if len(payload) <= IMAGE_TS_SIZE:
        raise ProtocolError(
            f"Payload IMG muito curto ({len(payload)} bytes); esperado > {IMAGE_TS_SIZE} bytes."
        )
    (ts,) = struct.unpack(IMAGE_TS_FORMAT, payload[:IMAGE_TS_SIZE])
    jpeg_bytes = payload[IMAGE_TS_SIZE:]
    return float(ts), jpeg_bytes


class StreamDecoder:
    """Decodificador incremental para streams TCP (trata fragmentação e coalescência)."""

    def __init__(self, max_payload_size: int = MAX_PAYLOAD_SIZE) -> None:
        self._buffer = bytearray()
        self._max_payload_size = max_payload_size

    def feed(self, chunk: bytes) -> list[Packet]:
        """Alimenta bytes recebidos do socket e retorna todos os pacotes completos."""
        if not chunk:
            return []
        self._buffer.extend(chunk)
        packets: list[Packet] = []

        while len(self._buffer) >= HEADER_SIZE:
            magic, raw_type, payload_len, seq = struct.unpack(
                HEADER_FORMAT, self._buffer[:HEADER_SIZE]
            )
            if magic != MAGIC_BYTES:
                self._buffer.clear()
                raise ProtocolError(
                    f"Magic bytes inválidos no cabeçalho TCP: {magic!r} (esperado {MAGIC_BYTES!r})."
                )
            try:
                msg_type = MsgType(raw_type)
            except ValueError as exc:
                self._buffer.clear()
                raise ProtocolError(f"MsgType desconhecido: 0x{raw_type:02X}.") from exc

            if payload_len > self._max_payload_size:
                self._buffer.clear()
                raise ProtocolError(
                    f"PayloadLen ({payload_len}) excede o limite ({self._max_payload_size})."
                )

            total_size = HEADER_SIZE + payload_len
            if len(self._buffer) < total_size:
                break

            payload = bytes(self._buffer[HEADER_SIZE:total_size])
            del self._buffer[:total_size]
            packets.append(Packet(msg_type=msg_type, seq=seq, payload=payload))

        return packets

    def clear(self) -> None:
        """Descarta bytes pendentes no buffer interno."""
        self._buffer.clear()


# ---------------------------------------------------------------------------
# Construtores e parsers de mensagens de alto nível
# ---------------------------------------------------------------------------


def build_takeoff_command(
    target_altitude_m: float = 1.80,
    timestamp: Optional[float] = None,
) -> dict[str, Any]:
    """Cria mensagem JSON de comando de decolagem."""
    return {
        "type": "takeoff",
        "target_altitude_m": float(target_altitude_m),
        "timestamp": time.time() if timestamp is None else float(timestamp),
    }


def build_velocity_command(
    vx: float,
    vy: float,
    vz: float,
    yaw_rate: float = 0.0,
    timestamp: Optional[float] = None,
) -> dict[str, Any]:
    """Cria mensagem JSON de comando de velocidade (unidades SI)."""
    return {
        "type": "velocity",
        "vx": float(vx),
        "vy": float(vy),
        "vz": float(vz),
        "yaw_rate": float(yaw_rate),
        "timestamp": time.time() if timestamp is None else float(timestamp),
    }


def build_emergency_hover_command(
    reason: str = "emergency",
    timestamp: Optional[float] = None,
) -> dict[str, Any]:
    """Cria mensagem JSON de parada imediata em voo pairado."""
    return {
        "type": "emergency_hover",
        "reason": str(reason),
        "timestamp": time.time() if timestamp is None else float(timestamp),
    }


def build_land_command(
    max_vz_mps: float = 0.50,
    timestamp: Optional[float] = None,
) -> dict[str, Any]:
    """Cria mensagem JSON de pouso suave controlado."""
    return {
        "type": "land",
        "max_vz_mps": float(max_vz_mps),
        "timestamp": time.time() if timestamp is None else float(timestamp),
    }


def build_return_to_home_command(
    timestamp: Optional[float] = None,
) -> dict[str, Any]:
    """Cria mensagem JSON de retorno controlado ao ponto inicial local."""
    return {
        "type": "return_to_home",
        "timestamp": time.time() if timestamp is None else float(timestamp),
    }


def build_heartbeat_message(
    sender: str = "pc",
    timestamp: Optional[float] = None,
) -> dict[str, Any]:
    """Cria mensagem JSON de heartbeat para watchdog e medição de latência."""
    return {
        "type": "heartbeat",
        "sender": sender,
        "timestamp": time.time() if timestamp is None else float(timestamp),
    }


def build_ack_message(
    command_type: str,
    ok: bool = True,
    ref_seq: int = 0,
    detail: str = "",
    timestamp: Optional[float] = None,
) -> dict[str, Any]:
    """Cria mensagem JSON de confirmação (`ack`) de comando."""
    return {
        "type": "ack",
        "command_type": command_type,
        "ok": bool(ok),
        "ref_seq": int(ref_seq),
        "detail": detail,
        "timestamp": time.time() if timestamp is None else float(timestamp),
    }


def build_telemetry_message(telemetry: Telemetry) -> dict[str, Any]:
    """Converte um `Telemetry` em dicionário serializável no protocolo JSON."""
    payload: dict[str, Any] = {
        "type": "telemetry",
        "x": float(telemetry.x),
        "y": float(telemetry.y),
        "z": float(telemetry.z),
        "vx": float(telemetry.vx),
        "vy": float(telemetry.vy),
        "vz": float(telemetry.vz),
        "roll": float(telemetry.roll),
        "pitch": float(telemetry.pitch),
        "yaw": float(telemetry.yaw),
        "battery_pct": float(telemetry.battery_pct),
        "flight_state": telemetry.flight_state.value,
        "position_valid": bool(telemetry.position_valid),
        "manual_override": bool(telemetry.manual_override),
        "manual_override_reason": str(telemetry.manual_override_reason),
        "timestamp": float(telemetry.timestamp),
    }
    if telemetry.virtual_stick_enabled is not None:
        payload["virtual_stick_enabled"] = bool(telemetry.virtual_stick_enabled)
    return payload


def parse_telemetry_dict(data: Mapping[str, Any]) -> Telemetry:
    """Converte mensagem JSON `telemetry` recebida do Android em `Telemetry`."""
    if data.get("type") != "telemetry":
        raise ProtocolError(f"Tipo esperado 'telemetry', recebido '{data.get('type')}'.")

    required_floats = (
        "x",
        "y",
        "z",
        "vx",
        "vy",
        "vz",
        "roll",
        "pitch",
        "yaw",
        "battery_pct",
        "timestamp",
    )
    values: dict[str, float] = {}
    for key in required_floats:
        raw = data.get(key)
        if isinstance(raw, bool) or not isinstance(raw, (int, float)):
            raise ProtocolError(f"Campo numérico de telemetria ausente/inválido: '{key}'.")
        values[key] = float(raw)

    raw_state = str(data.get("flight_state", FlightState.FLYING.value))
    try:
        flight_state = FlightState(raw_state)
    except ValueError:
        flight_state = FlightState.FLYING

    pos_valid_raw = data.get("position_valid", True)
    if not isinstance(pos_valid_raw, bool):
        raise ProtocolError("Campo 'position_valid' deve ser booleano.")

    manual_override_raw = data.get("manual_override", False)
    if not isinstance(manual_override_raw, bool):
        raise ProtocolError("Campo 'manual_override' deve ser booleano.")

    manual_override_reason_raw = data.get("manual_override_reason", "")
    manual_override_reason = (
        str(manual_override_reason_raw) if manual_override_reason_raw is not None else ""
    )

    vs_raw = data.get("virtual_stick_enabled", None)
    if vs_raw is not None and not isinstance(vs_raw, bool):
        raise ProtocolError("Campo 'virtual_stick_enabled' deve ser booleano ou nulo.")

    return Telemetry(
        x=values["x"],
        y=values["y"],
        z=values["z"],
        vx=values["vx"],
        vy=values["vy"],
        vz=values["vz"],
        roll=values["roll"],
        pitch=values["pitch"],
        yaw=values["yaw"],
        battery_pct=values["battery_pct"],
        flight_state=flight_state,
        timestamp=values["timestamp"],
        position_valid=pos_valid_raw,
        manual_override=manual_override_raw,
        manual_override_reason=manual_override_reason,
        virtual_stick_enabled=vs_raw,
    )
