"""Testes unitários do protocolo binário multiplexado TCP/JSON/JPEG (Etapa 3)."""

from __future__ import annotations

import struct

import pytest

from communication.protocol import (
    HEADER_FORMAT,
    HEADER_SIZE,
    MAGIC_BYTES,
    MsgType,
    ProtocolError,
    StreamDecoder,
    build_emergency_hover_command,
    build_land_command,
    build_takeoff_command,
    build_telemetry_message,
    build_velocity_command,
    decode_image_payload,
    decode_json_payload,
    encode_image_packet,
    encode_json_packet,
    encode_packet,
    parse_telemetry_dict,
)
from core.models import FlightState, Telemetry


def test_header_is_exactly_9_bytes() -> None:
    assert HEADER_SIZE == 9
    raw = encode_packet(MsgType.CMD, b"{}", seq=42)
    assert len(raw) == 9 + 2
    magic, msg_type, payload_len, seq = struct.unpack(HEADER_FORMAT, raw[:9])
    assert magic == MAGIC_BYTES
    assert msg_type == MsgType.CMD
    assert payload_len == 2
    assert seq == 42


def test_json_commands_and_telemetry_roundtrip() -> None:
    cmds = [
        build_takeoff_command(1.80, timestamp=100.0),
        build_velocity_command(0.2, -0.1, 0.05, 0.3, timestamp=100.1),
        build_emergency_hover_command("operator_abort", timestamp=100.2),
        build_land_command(0.45, timestamp=100.3),
    ]
    decoder = StreamDecoder()
    stream = b"".join(encode_json_packet(MsgType.CMD, c, seq=i) for i, c in enumerate(cmds))

    # Alimenta em pedaços pequenos (simulando fragmentação TCP)
    received = []
    for idx in range(0, len(stream), 7):
        received.extend(decoder.feed(stream[idx : idx + 7]))

    assert len(received) == 4
    decoded_types = [decode_json_payload(p.payload)["type"] for p in received]
    assert decoded_types == ["takeoff", "velocity", "emergency_hover", "land"]

    tel = Telemetry(
        x=1.5,
        y=0.5,
        z=1.8,
        vx=0.1,
        vy=0.0,
        vz=0.0,
        roll=0.01,
        pitch=-0.02,
        yaw=1.57,
        battery_pct=88.5,
        flight_state=FlightState.FLYING,
        timestamp=200.5,
        position_valid=True,
    )
    tel_raw = encode_json_packet(MsgType.TEL, build_telemetry_message(tel), seq=9)
    tel_pkts = decoder.feed(tel_raw)
    assert len(tel_pkts) == 1
    parsed = parse_telemetry_dict(decode_json_payload(tel_pkts[0].payload))
    assert parsed == tel


def test_image_packet_roundtrip() -> None:
    fake_jpeg = b"\xff\xd8\xff\xe0MOCK_JPEG_DATA\xff\xd9"
    raw = encode_image_packet(fake_jpeg, timestamp=1234.567, seq=77)
    decoder = StreamDecoder()
    packets = decoder.feed(raw)
    assert len(packets) == 1
    assert packets[0].msg_type is MsgType.IMG
    assert packets[0].seq == 77

    ts, jpeg = decode_image_payload(packets[0].payload)
    assert ts == pytest.approx(1234.567)
    assert jpeg == fake_jpeg


def test_protocol_rejects_corrupted_packets() -> None:
    decoder = StreamDecoder(max_payload_size=128)

    # Magic inválido
    bad_magic = struct.pack(HEADER_FORMAT, b"XX", int(MsgType.CMD), 2, 1) + b"{}"
    with pytest.raises(ProtocolError, match="Magic bytes inválidos"):
        decoder.feed(bad_magic)

    # MsgType desconhecido
    bad_type = struct.pack(HEADER_FORMAT, MAGIC_BYTES, 0x99, 2, 1) + b"{}"
    with pytest.raises(ProtocolError, match="MsgType desconhecido"):
        decoder.feed(bad_type)

    # Payload acima do limite
    oversize = struct.pack(HEADER_FORMAT, MAGIC_BYTES, int(MsgType.CMD), 256, 1)
    with pytest.raises(ProtocolError, match="excede o limite"):
        decoder.feed(oversize)

    # JSON sem timestamp
    with pytest.raises(ProtocolError, match="timestamp"):
        decode_json_payload(b'{"type":"takeoff"}')

    # IMG curto demais
    with pytest.raises(ProtocolError, match="muito curto"):
        decode_image_payload(b"1234")
