"""Testes integrados da Etapa 4: MissionManager, P1, P2, R04 e Watchdog TCP."""

from __future__ import annotations

import csv
from dataclasses import replace
from pathlib import Path
import time
from typing import Optional

import pytest

from communication.mock_android_client import MockAndroidClient
from core.config_loader import ConfigLoader
from core.mission_manager import MissionManager
from core.models import (
    BalloonDetection,
    CameraFrame,
    DistanceEstimate,
    DistanceEstimateMethod,
    FailureReason,
    LoggingConfig,
    NetworkConfig,
    PerceptionResult,
    Telemetry,
    Vector3D,
)
from drone.android_bridge.android_bridge_adapter import AndroidBridgeAdapter
from drone.simulator.drone_simulator import DroneSimulator
from logging_system.telemetry_logger import TelemetryLogger
from missions.balloon_search import BalloonSearchMission
from missions.square_flight import SquareFlightMission
from safety.safety_supervisor import SafetySupervisor
from states.events import MissionState

PROJECT_ROOT = Path(__file__).resolve().parent.parent
SYSTEM_YAML = PROJECT_ROOT / "config" / "system.yaml"
PROJECT1_YAML = PROJECT_ROOT / "config" / "project1_square.yaml"
PROJECT2_YAML = PROJECT_ROOT / "config" / "project2_balloons.yaml"


def _make_logger(tmp_path: Path, prefix: str) -> TelemetryLogger:
    return TelemetryLogger(
        LoggingConfig(
            output_dir=str(tmp_path),
            level="INFO",
            csv_flush_interval_s=0.2,
            save_frames=False,
        ),
        session_prefix=prefix,
    )


def test_project1_square_mission_end_to_end_with_4_holds_and_no_return_hold(
    tmp_path: Path,
) -> None:
    app_cfg = ConfigLoader.load_app_config(SYSTEM_YAML, PROJECT1_YAML)
    sim = DroneSimulator(
        max_vxy_mps=app_cfg.system.safety.max_vxy_mps,
        max_vz_mps=app_cfg.system.safety.max_vz_mps,
        max_accel_mps2=app_cfg.system.safety.max_accel_mps2,
        realtime=False,
    )
    sim.connect()

    now_mono = [0.0]
    safety = SafetySupervisor(app_cfg.system.safety)
    logger = _make_logger(tmp_path, "p1_e2e")
    manager = MissionManager(
        config=app_cfg,
        drone=sim,
        safety_supervisor=safety,
        telemetry_logger=logger,
        clock=lambda: now_mono[0],
    )
    assert isinstance(manager.strategy, SquareFlightMission)

    assert manager.start_mission(now_s=now_mono[0]) is True
    assert manager.state is MissionState.TAKEOFF

    dt = 0.1
    max_steps = 4500  # até 450 s simulados (~4x60s + deslocamentos + pouso)
    entered_hold_count = 0
    prev_state = manager.state
    hold_started_after_return = False
    saw_return = False

    for _ in range(max_steps):
        sim.step(dt)
        now_mono[0] += dt
        tel = sim.get_telemetry()
        assert tel is not None
        snap = manager.step(now_mono_s=now_mono[0], now_wall_s=tel.timestamp)

        if snap.state is MissionState.RETURN:
            saw_return = True
        if snap.state is MissionState.HOLD and prev_state is not MissionState.HOLD:
            entered_hold_count += 1
            if saw_return:
                hold_started_after_return = True
        prev_state = snap.state

        if snap.state is MissionState.COMPLETED:
            break

    logger.stop()
    sim.disconnect()

    assert manager.state is MissionState.COMPLETED
    assert manager.strategy.completed_waypoints == ("A", "B", "C", "D")
    assert entered_hold_count == 4
    assert hold_started_after_return is False

    assert logger.csv_path is not None and logger.csv_path.exists()
    with logger.csv_path.open("r", encoding="utf-8", newline="") as f:
        rows = list(csv.DictReader(f))
    assert len(rows) > 100
    assert any(r["state"] == "HOLD" and float(r["hold_elapsed_s"]) >= 59.9 for r in rows)


def test_project1_hold_resets_when_leaving_tolerance(tmp_path: Path) -> None:
    app_cfg = ConfigLoader.load_app_config(SYSTEM_YAML, PROJECT1_YAML)
    sim = DroneSimulator(realtime=False)
    sim.connect()

    now_mono = [0.0]
    safety = SafetySupervisor(app_cfg.system.safety)
    manager = MissionManager(
        config=app_cfg,
        drone=sim,
        safety_supervisor=safety,
        clock=lambda: now_mono[0],
    )
    assert manager.start_mission(now_s=now_mono[0]) is True

    dt = 0.1
    perturbed = False
    for _ in range(1500):
        sim.step(dt)
        now_mono[0] += dt
        tel = sim.get_telemetry()
        assert tel is not None
        snap = manager.step(now_mono_s=now_mono[0], now_wall_s=tel.timestamp)

        # Quando atingir ~15 s em HOLD no vértice A, empurra o drone para fora de ±0,30 m
        if not perturbed and snap.state is MissionState.HOLD and snap.hold_elapsed_s >= 15.0:
            perturbed = True
            sim._x = 0.50  # fora da tolerância de 0,30 m de A(0,0)

        if len(manager.strategy.completed_waypoints) == 1:
            break

    sim.disconnect()
    assert perturbed is True
    assert manager.state_machine.hold_reset_count >= 1
    assert manager.strategy.completed_waypoints == ("A",)


def test_project2_balloon_mission_tracks_completed_target_and_prevents_duplicates(
    tmp_path: Path,
) -> None:
    app_cfg = ConfigLoader.load_app_config(SYSTEM_YAML, PROJECT2_YAML)
    # Reduz tempo de varredura sem alvo no teste para execução rápida após concluir o balão
    fast_search = replace(
        app_cfg.mission.search,
        full_scan_timeout_s=4.0,
        max_search_cycles_without_target=1,
        min_confirmation_frames=2,
    )
    fast_mission = replace(app_cfg.mission, search=fast_search)
    app_cfg = replace(app_cfg, mission=fast_mission)

    sim = DroneSimulator(
        max_vxy_mps=app_cfg.system.safety.max_vxy_mps,
        max_vz_mps=app_cfg.system.safety.max_vz_mps,
        max_accel_mps2=app_cfg.system.safety.max_accel_mps2,
        realtime=False,
    )
    sim.connect()

    # Balão vermelho (alvo) em (1.0, 0.0, 1.80) e balão verde (não-alvo) em (0.0, 1.0, 1.80)
    red_balloon_pos = Vector3D(1.0, 0.0, 1.80)
    balloon_radius = fast_mission.estimation.balloon_diameter_m / 2.0
    cam_offset = fast_mission.estimation.camera_to_prop_offset_m

    def mock_perception(frame: CameraFrame, tel: Telemetry) -> PerceptionResult:
        _ = frame
        import math

        # Projeta o balão vermelho real (1.0, 0.0, 1.80) no campo de visão da câmera do drone
        dx = red_balloon_pos.x - tel.x
        dy = red_balloon_pos.y - tel.y
        cos_y = math.cos(tel.yaw)
        sin_y = math.sin(tel.yaw)
        forward = dx * cos_y + dy * sin_y
        right = dx * sin_y - dy * cos_y

        det_green = BalloonDetection(
            color="green",
            is_target=False,
            center_x_px=500.0,
            center_y_px=180.0,
            radius_px=30.0,
            area_px=2800.0,
            timestamp=tel.timestamp,
        )

        # Só detecta o balão vermelho quando está no FOV frontal da câmera
        if forward <= 0.10 or abs(right / forward) > 0.60:
            return PerceptionResult(
                timestamp=tel.timestamp,
                detections=(det_green,),
                selected_target=None,
                distance_estimate=None,
                frame_width=640,
                frame_height=360,
                valid=True,
            )

        center_dist = math.hypot(dx, dy)
        surface_dist = center_dist - balloon_radius - cam_offset
        offset_x_norm = max(-1.0, min(1.0, (right / forward) / 0.60))
        det_red = BalloonDetection(
            color="red",
            is_target=True,
            center_x_px=320.0 + offset_x_norm * 320.0,
            center_y_px=180.0,
            radius_px=45.0,
            area_px=6360.0,
            timestamp=tel.timestamp,
        )
        est = DistanceEstimate(
            distance_m=surface_dist,
            uncertainty_m=0.005,
            valid=True,
            method=DistanceEstimateMethod.APPARENT_SIZE,
            center_offset_x_norm=offset_x_norm,
            center_offset_y_norm=0.0,
            timestamp=tel.timestamp,
        )
        return PerceptionResult(
            timestamp=tel.timestamp,
            detections=(det_red, det_green),
            selected_target=det_red,
            distance_estimate=est,
            frame_width=640,
            frame_height=360,
            valid=True,
        )

    now_mono = [0.0]
    safety = SafetySupervisor(app_cfg.system.safety)
    logger = _make_logger(tmp_path, "p2_e2e")
    manager = MissionManager(
        config=app_cfg,
        drone=sim,
        safety_supervisor=safety,
        telemetry_logger=logger,
        perception_provider=mock_perception,
        clock=lambda: now_mono[0],
    )
    assert isinstance(manager.strategy, BalloonSearchMission)
    assert manager.start_mission(now_s=now_mono[0]) is True

    dt = 0.1
    for _ in range(2500):
        sim.step(dt)
        now_mono[0] += dt
        tel = sim.get_telemetry()
        assert tel is not None
        snap = manager.step(now_mono_s=now_mono[0], now_wall_s=tel.timestamp)
        if snap.state is MissionState.COMPLETED:
            break

    logger.stop()
    sim.disconnect()

    # Deve concluir exatamente 1 vez o balão vermelho, ignorar re-seleção duplicada (R04),
    # encerrar a busca após full_scan_timeout_s, retornar e pousar suavemente!
    assert manager.state is MissionState.COMPLETED
    assert len(manager.strategy.completed_balloons) == 1
    assert manager.strategy.completed_balloons[0].color == "red"


def test_project2_wait_recovery_timeout_returns_to_search() -> None:
    app_cfg = ConfigLoader.load_app_config(SYSTEM_YAML, PROJECT2_YAML)
    sim = DroneSimulator(realtime=False)
    sim.connect()

    provide_target = [True]

    def intermittent_perception(frame: CameraFrame, tel: Telemetry) -> Optional[PerceptionResult]:
        _ = frame
        if not provide_target[0]:
            return PerceptionResult(timestamp=tel.timestamp, detections=(), valid=True)
        det = BalloonDetection(
            color="blue",
            is_target=True,
            center_x_px=320.0,
            center_y_px=180.0,
            radius_px=30.0,
            area_px=2800.0,
            timestamp=tel.timestamp,
        )
        est = DistanceEstimate(
            distance_m=0.40,
            uncertainty_m=0.01,
            valid=True,
            method=DistanceEstimateMethod.APPARENT_SIZE,
            timestamp=tel.timestamp,
        )
        return PerceptionResult(
            timestamp=tel.timestamp,
            detections=(det,),
            selected_target=det,
            distance_estimate=est,
            valid=True,
        )

    now_mono = [0.0]
    manager = MissionManager(
        config=app_cfg,
        drone=sim,
        safety_supervisor=SafetySupervisor(app_cfg.system.safety),
        perception_provider=intermittent_perception,
        clock=lambda: now_mono[0],
    )
    manager.start_mission(now_s=now_mono[0])

    dt = 0.1
    entered_recovery = False
    returned_to_search = False
    for _ in range(400):
        sim.step(dt)
        now_mono[0] += dt
        tel = sim.get_telemetry()
        assert tel is not None
        snap = manager.step(now_mono_s=now_mono[0], now_wall_s=tel.timestamp)

        if snap.state is MissionState.APPROACH and provide_target[0]:
            provide_target[0] = False  # Simula perda de detecção
        elif snap.state is MissionState.WAIT_RECOVERY:
            entered_recovery = True
        elif entered_recovery and snap.state is MissionState.SEARCH_OR_MOVE:
            returned_to_search = True
            break

    sim.disconnect()
    assert entered_recovery is True
    assert returned_to_search is True


def test_manual_emergency_abort_vs_critical_battery_auto_land() -> None:
    app_cfg = ConfigLoader.load_app_config(SYSTEM_YAML, PROJECT1_YAML)
    sim = DroneSimulator(realtime=False)
    sim.connect()

    now_mono = [0.0]
    manager = MissionManager(
        config=app_cfg,
        drone=sim,
        safety_supervisor=SafetySupervisor(app_cfg.system.safety),
        clock=lambda: now_mono[0],
    )
    manager.start_mission(now_s=now_mono[0])
    for _ in range(100):
        sim.step(0.1)
        now_mono[0] += 0.1
        tel = sim.get_telemetry()
        assert tel is not None
        manager.step(now_mono_s=now_mono[0], now_wall_s=tel.timestamp)

    # 1. Abort manual: entra em EMERGENCY_ABORT e NÃO força pouso automático
    manager.emergency_abort("operator_button_click", now_s=now_mono[0])
    assert manager.state is MissionState.EMERGENCY_ABORT
    sim.step(0.1)
    now_mono[0] += 0.1
    tel = sim.get_telemetry()
    assert tel is not None
    manager.step(now_mono_s=now_mono[0], now_wall_s=tel.timestamp)
    assert manager.state is MissionState.EMERGENCY_ABORT

    # Operador escolhe Retorno após abort manual
    assert manager.request_return(now_s=now_mono[0]) is True
    assert manager.state is MissionState.RETURN

    # 2. Falha crítica de bateria (<= 20%): entra em EMERGENCY_ABORT e aciona pouso automático
    sim.set_battery_pct(18.0)
    sim.step(0.1)
    now_mono[0] += 0.1
    tel = sim.get_telemetry()
    assert tel is not None
    manager.step(now_mono_s=now_mono[0], now_wall_s=tel.timestamp)
    assert manager.last_failure_reason is FailureReason.BATTERY_CRITICAL
    assert manager.state is MissionState.SOFT_LANDING

    sim.disconnect()


def test_android_bridge_watchdog_triggers_comm_lost_emergency_abort_immediately(
    tmp_path: Path,
) -> None:
    app_cfg = ConfigLoader.load_app_config(SYSTEM_YAML, PROJECT1_YAML)
    net_cfg = NetworkConfig(
        host="127.0.0.1",
        port=0,
        watchdog_timeout_s=0.5,
        connect_timeout_s=3.0,
        heartbeat_interval_s=0.15,
        frame_width=640,
        frame_height=360,
    )
    adapter = AndroidBridgeAdapter(net_cfg, announce_console=False)
    client: MockAndroidClient | None = None
    logger = _make_logger(tmp_path, "tcp_watchdog")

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

        safety = SafetySupervisor(app_cfg.system.safety)
        manager = MissionManager(
            config=app_cfg,
            drone=adapter,
            safety_supervisor=safety,
            telemetry_logger=logger,
        )

        # Inicia missão (entra em TAKEOFF)
        assert manager.start_mission() is True
        assert manager.state is MissionState.TAKEOFF

        # Pausa telemetria no celular simulado -> watchdog de 0,5 s deve disparar imediatamente
        # SEM sequer precisar chamar manager.step()!
        client.pause_telemetry()

        deadline = time.monotonic() + 2.0
        while time.monotonic() < deadline:
            if manager.state is MissionState.EMERGENCY_ABORT:
                break
            time.sleep(0.02)

        assert manager.state is MissionState.EMERGENCY_ABORT
        assert manager.last_failure_reason is FailureReason.COMM_LOST

        # No próximo ciclo da malha, com falha crítica de comunicação e socket ainda aberto,
        # transita para pouso suave automático no lugar
        snap = manager.step()
        assert snap.state is MissionState.SOFT_LANDING
    finally:
        logger.stop()
        if client is not None:
            client.disconnect()
        adapter.disconnect()
