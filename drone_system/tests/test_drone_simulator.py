"""Testes unitários do DroneSimulator e da fábrica de backends (Etapa 3)."""

from __future__ import annotations

from pathlib import Path

import numpy as np
import pytest

from core.config_loader import ConfigLoader
from core.models import BackendType, ConnectionState, FlightState, Vector3D
from drone.android_bridge.android_bridge_adapter import AndroidBridgeAdapter
from drone.factory import create_drone
from drone.simulator.drone_simulator import DroneSimulator, SimulatedBalloon

PROJECT_ROOT = Path(__file__).resolve().parent.parent


def test_simulator_takeoff_velocity_hover_return_and_soft_landing() -> None:
    sim = DroneSimulator(
        max_vxy_mps=0.45,
        max_vz_mps=0.30,
        max_accel_mps2=0.50,
        realtime=False,
    )
    assert sim.is_connected() is False
    assert sim.connect() is True
    assert sim.get_connection_state() is ConnectionState.CONNECTED

    # Decolagem até 1,80 m (P01)
    assert sim.takeoff(target_altitude_m=1.80) is True
    for _ in range(150):
        sim.step(0.1)

    tel = sim.get_telemetry()
    assert tel is not None
    assert tel.altitude_m == pytest.approx(1.80, abs=0.05)
    assert tel.flight_state is FlightState.HOVERING

    # Comando de velocidade acima do limite deve ser saturado em max_vxy_mps=0.45
    assert sim.send_velocity_command(2.0, 0.0, 0.0, 0.0) is True
    for _ in range(30):
        sim.step(0.1)

    tel = sim.get_telemetry()
    assert tel is not None
    assert tel.horizontal_speed <= 0.45 + 1e-6
    assert tel.x > 0.5

    # Parada imediata em emergency_hover zera velocidades instantaneamente
    assert sim.emergency_hover(reason="teste_emergencia") is True
    tel = sim.get_telemetry()
    assert tel is not None
    assert tel.vx == 0.0 and tel.vy == 0.0 and tel.vz == 0.0
    assert tel.flight_state is FlightState.HOVERING

    # Retorno ao ponto inicial (0, 0)
    assert sim.return_to_home() is True
    for _ in range(150):
        sim.step(0.1)
    tel = sim.get_telemetry()
    assert tel is not None
    assert tel.position.distance_xy(Vector3D(0.0, 0.0, 1.80)) < 0.10

    # Pouso suave com velocidade vertical <= 0,50 m/s (P04)
    assert sim.land(max_vz_mps=0.50) is True
    max_descent_vz = 0.0
    for _ in range(150):
        sim.step(0.1)
        t = sim.get_telemetry()
        assert t is not None
        max_descent_vz = max(max_descent_vz, abs(t.vz))
        if t.flight_state is FlightState.LANDED:
            break

    tel = sim.get_telemetry()
    assert tel is not None
    assert tel.flight_state is FlightState.LANDED
    assert tel.altitude_m == pytest.approx(0.0, abs=0.01)
    assert max_descent_vz <= 0.50 + 1e-6

    sim.disconnect()
    assert sim.is_connected() is False


def test_simulator_renders_synthetic_balloon_frame() -> None:
    balloon = SimulatedBalloon(
        name="red_1",
        color="red",
        position=Vector3D(1.0, 0.0, 1.80),
        diameter_m=0.25,
    )
    sim = DroneSimulator(
        frame_width=640,
        frame_height=360,
        focal_length_px=520.0,
        realtime=False,
        balloons=[balloon],
    )
    sim.connect()
    sim.takeoff(1.80)
    for _ in range(120):
        sim.step(0.1)

    frame = sim.get_latest_frame()
    assert frame is not None
    assert frame.width == 640 and frame.height == 360
    assert isinstance(frame.image, np.ndarray)
    assert frame.image.shape == (360, 640, 3)

    # Centro do quadro deve conter o pixel vermelho do balão (B=15, G=15, R=230)
    center_bgr = frame.image[180, 320]
    assert int(center_bgr[2]) > 200
    assert int(center_bgr[0]) < 50
    sim.disconnect()


def test_simulator_fault_injection() -> None:
    sim = DroneSimulator(realtime=False)
    sim.connect()
    sim.set_battery_pct(18.0)
    sim.set_position_valid(False)

    tel = sim.get_telemetry()
    assert tel is not None
    assert tel.battery_pct == pytest.approx(18.0)
    assert tel.position_valid is False

    sim.set_telemetry_frozen(True)
    assert sim.is_communication_healthy() is False
    assert sim.get_connection_state() is ConnectionState.TIMEOUT
    assert sim.send_velocity_command(0.1, 0.0, 0.0) is False
    sim.disconnect()


def test_factory_creates_backend_from_yaml() -> None:
    app_cfg = ConfigLoader.load_app_config(
        PROJECT_ROOT / "config" / "system.yaml",
        PROJECT_ROOT / "config" / "project2_balloons.yaml",
    )
    sim_drone = create_drone(app_cfg.system, app_cfg.mission, realtime_sim=False)
    assert isinstance(sim_drone, DroneSimulator)

    from dataclasses import replace

    dji_sys = replace(app_cfg.system, backend=BackendType.DJI_ANDROID)
    dji_drone = create_drone(dji_sys, app_cfg.mission, announce_console=False)
    assert isinstance(dji_drone, AndroidBridgeAdapter)
