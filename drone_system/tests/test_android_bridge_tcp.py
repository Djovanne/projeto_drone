"""Testes de integração TCP reais entre AndroidBridgeAdapter e MockAndroidClient (Etapa 3)."""

from __future__ import annotations

import threading
import time

import numpy as np
import pytest

from communication.mock_android_client import MockAndroidClient, build_arg_parser
from core.models import ConnectionState, FlightState, NetworkConfig
from drone.android_bridge.android_bridge_adapter import AndroidBridgeAdapter


def _make_local_network_config(watchdog_timeout_s: float = 0.5) -> NetworkConfig:
    return NetworkConfig(
        host="127.0.0.1",
        port=0,  # Porta efêmera livre para evitar conflitos em testes
        watchdog_timeout_s=watchdog_timeout_s,
        connect_timeout_s=3.0,
        heartbeat_interval_s=0.15,
        frame_width=640,
        frame_height=360,
    )


def _wait_until(predicate, timeout_s: float = 3.0, interval_s: float = 0.02) -> bool:
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        if predicate():
            return True
        time.sleep(interval_s)
    return False


def test_tcp_server_announces_ip_and_port(capsys: pytest.CaptureFixture[str]) -> None:
    adapter = AndroidBridgeAdapter(_make_local_network_config(), announce_console=True)
    try:
        assert adapter.connect() is True
        assert adapter.bound_port > 0
        out = capsys.readouterr().out
        assert f"127.0.0.1:{adapter.bound_port}" in out
        assert "Watchdog configurado: 0.50 s" in out
    finally:
        adapter.disconnect()


def test_android_bridge_full_tcp_commands_telemetry_and_jpeg() -> None:
    adapter = AndroidBridgeAdapter(_make_local_network_config(0.5), announce_console=False)
    client: MockAndroidClient | None = None
    try:
        assert adapter.connect() is True
        client = MockAndroidClient(
            host="127.0.0.1",
            port=adapter.bound_port,
            telemetry_hz=20.0,
            video_hz=15.0,
            frame_width=640,
            frame_height=360,
            with_balloons=True,
        )
        assert client.connect(timeout_s=2.0) is True
        assert adapter.wait_for_android_client(timeout_s=2.0) is True
        assert adapter.is_connected() is True
        assert adapter.is_communication_healthy() is True
        assert adapter.get_connection_state() is ConnectionState.CONNECTED

        # Aguarda recebimento de frame JPEG decodificado
        assert _wait_until(lambda: adapter.get_latest_frame() is not None, timeout_s=2.0)
        frame = adapter.get_latest_frame()
        assert frame is not None
        assert frame.width == 640 and frame.height == 360
        assert isinstance(frame.image, np.ndarray)
        assert frame.image.shape == (360, 640, 3)

        # 1. Envia takeoff via protocolo binário
        assert adapter.takeoff(target_altitude_m=1.80) is True
        assert _wait_until(
            lambda: (t := adapter.get_telemetry()) is not None and t.altitude_m > 0.2,
            timeout_s=2.0,
        )

        # Aguarda atingir voo pairado ou força estado após subir
        assert _wait_until(
            lambda: (t := adapter.get_telemetry()) is not None
            and t.flight_state in (FlightState.HOVERING, FlightState.FLYING),
            timeout_s=5.0,
        )

        # 2. Envia comando de velocidade
        assert adapter.send_velocity_command(0.30, 0.0, 0.0, 0.0) is True
        assert _wait_until(
            lambda: (t := adapter.get_telemetry()) is not None and t.x > 0.03,
            timeout_s=2.0,
        )

        # 3. Envia emergency_hover e confirma velocidades zeradas
        assert adapter.emergency_hover(reason="teste_botao_emergencia") is True
        assert _wait_until(
            lambda: (t := adapter.get_telemetry()) is not None
            and t.flight_state is FlightState.HOVERING
            and abs(t.vx) < 1e-6,
            timeout_s=2.0,
        )

        # 4. Envia land e confirma transição para LANDING/LANDED
        assert adapter.land(max_vz_mps=0.45) is True
        assert _wait_until(
            lambda: (t := adapter.get_telemetry()) is not None
            and t.flight_state in (FlightState.LANDING, FlightState.LANDED),
            timeout_s=2.0,
        )

        # Confirma que os 4 comandos exigidos chegaram pelo protocolo binário
        received_types = [cmd["type"] for cmd in client.get_received_commands()]
        for expected in ("takeoff", "velocity", "emergency_hover", "land"):
            assert expected in received_types
    finally:
        if client is not None:
            client.disconnect()
        adapter.disconnect()


def test_android_bridge_watchdog_triggers_after_0_5s() -> None:
    watchdog_events: list[str] = []
    event_signal = threading.Event()

    def _on_watchdog(reason: str) -> None:
        watchdog_events.append(reason)
        event_signal.set()

    adapter = AndroidBridgeAdapter(
        _make_local_network_config(watchdog_timeout_s=0.5),
        on_watchdog_timeout=_on_watchdog,
        announce_console=False,
    )
    client: MockAndroidClient | None = None
    try:
        assert adapter.connect() is True
        client = MockAndroidClient(
            host="127.0.0.1",
            port=adapter.bound_port,
            telemetry_hz=20.0,
            video_hz=0.0,
        )
        assert client.connect(timeout_s=2.0) is True
        assert adapter.wait_for_android_client(timeout_s=2.0) is True
        assert adapter.is_communication_healthy() is True

        # Simula travamento de telemetria no celular
        t0 = time.monotonic()
        client.pause_telemetry()

        # Deve disparar o watchdog logo após 0,5 s (com folga para agendamento do SO)
        assert event_signal.wait(timeout=1.5) is True
        elapsed = time.monotonic() - t0
        assert elapsed >= 0.45

        assert adapter.watchdog_tripped is True
        assert adapter.is_communication_healthy() is False
        assert adapter.get_connection_state() is ConnectionState.TIMEOUT
        assert len(watchdog_events) >= 1
        assert "Watchdog disparado" in watchdog_events[0]

        # Com watchdog disparado, comandos de movimento devem ser bloqueados
        assert adapter.send_velocity_command(0.2, 0.0, 0.0, 0.0) is False
    finally:
        if client is not None:
            client.disconnect()
        adapter.disconnect()


def test_android_bridge_detects_client_disconnect() -> None:
    disconnect_event = threading.Event()
    reasons: list[str] = []

    def _on_fail(reason: str) -> None:
        reasons.append(reason)
        disconnect_event.set()

    adapter = AndroidBridgeAdapter(
        _make_local_network_config(watchdog_timeout_s=0.5),
        on_watchdog_timeout=_on_fail,
        announce_console=False,
    )
    client: MockAndroidClient | None = None
    try:
        assert adapter.connect() is True
        client = MockAndroidClient(
            host="127.0.0.1",
            port=adapter.bound_port,
            telemetry_hz=20.0,
            video_hz=0.0,
        )
        assert client.connect(timeout_s=2.0) is True
        assert adapter.wait_for_android_client(timeout_s=2.0) is True

        # Encerra abruptamente o cliente
        client.disconnect()
        client = None

        assert disconnect_event.wait(timeout=1.5) is True
        assert adapter.is_communication_healthy() is False
        assert adapter.get_connection_state() is ConnectionState.LISTENING
        assert any("perdida" in r for r in reasons)
    finally:
        if client is not None:
            client.disconnect()
        adapter.disconnect()


def test_mock_android_client_cli_arguments() -> None:
    parser = build_arg_parser()
    args = parser.parse_args(["--host", "192.168.137.1", "--port", "5050", "--rate", "20"])
    assert args.host == "192.168.137.1"
    assert args.port == 5050
    assert args.rate == pytest.approx(20.0)


def test_telemetry_receipt_timestamp_handles_android_clock_skew() -> None:
    import socket as _socket
    from communication.protocol import MsgType, build_telemetry_message, encode_json_packet
    from core.models import Telemetry

    adapter = AndroidBridgeAdapter(_make_local_network_config(0.5), announce_console=False)
    raw_sock: _socket.socket | None = None
    try:
        assert adapter.connect() is True
        raw_sock = _socket.create_connection(("127.0.0.1", adapter.bound_port), timeout=2.0)
        # Simula celular com relógio 1,2 s atrasado em relação ao PC (clock skew real)
        skewed_tel = Telemetry(
            x=0.0,
            y=0.0,
            z=0.0,
            vx=0.0,
            vy=0.0,
            vz=0.0,
            roll=0.0,
            pitch=0.0,
            yaw=0.0,
            battery_pct=90.0,
            flight_state=FlightState.IDLE,
            timestamp=time.time() - 1.2,
            position_valid=True,
        )
        pkt = encode_json_packet(MsgType.TEL, build_telemetry_message(skewed_tel), seq=1)
        raw_sock.sendall(pkt)

        assert _wait_until(lambda: adapter.get_telemetry() is not None, timeout_s=2.0)
        tel = adapter.get_telemetry()
        assert tel is not None
        # Timestamp deve refletir o instante de recepção no PC, sem falso telemetry_stale
        assert tel.age_s(time.time()) < 0.25
        assert adapter.is_communication_healthy() is True
    finally:
        if raw_sock is not None:
            raw_sock.close()
        adapter.disconnect()
