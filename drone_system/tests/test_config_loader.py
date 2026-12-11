"""Testes automatizados dos modelos de dados e do ConfigLoader (Etapa 2)."""

from __future__ import annotations

import copy
from pathlib import Path
from typing import Any

import pytest
import yaml

from core.config_loader import ConfigLoader, ConfigValidationError
from core.models import (
    BackendType,
    BalloonDetection,
    BalloonMissionConfig,
    FlightState,
    MissionType,
    PerceptionResult,
    SquareMissionConfig,
    Telemetry,
    Vector3D,
    VelocityCommand,
)

PROJECT_ROOT = Path(__file__).resolve().parent.parent
CONFIG_DIR = PROJECT_ROOT / "config"
SYSTEM_YAML = CONFIG_DIR / "system.yaml"
PROJECT1_YAML = CONFIG_DIR / "project1_square.yaml"
PROJECT2_YAML = CONFIG_DIR / "project2_balloons.yaml"


def _load_raw_yaml(path: Path) -> dict[str, Any]:
    return yaml.safe_load(path.read_text(encoding="utf-8"))


def _write_yaml(path: Path, data: Any) -> Path:
    path.write_text(yaml.safe_dump(data, sort_keys=False), encoding="utf-8")
    return path


# ---------------------------------------------------------------------------
# Testes dos arquivos YAML oficiais do projeto
# ---------------------------------------------------------------------------


def test_load_official_project1_app_config() -> None:
    app_cfg = ConfigLoader.load_app_config(SYSTEM_YAML, PROJECT1_YAML)

    assert app_cfg.system.backend is BackendType.SIMULATION
    assert app_cfg.system.loop_hz == pytest.approx(10.0)
    assert app_cfg.system.network.watchdog_timeout_s == pytest.approx(1.0)
    assert app_cfg.system.network.heartbeat_interval_s == pytest.approx(0.50)
    assert app_cfg.system.safety.min_battery_pct == pytest.approx(20.0)
    assert app_cfg.system.safety.max_mission_time_s == pytest.approx(600.0)
    assert app_cfg.system.safety.max_vxy_mps == pytest.approx(0.45)
    assert app_cfg.system.safety.max_vz_mps == pytest.approx(0.30)
    assert app_cfg.system.safety.approach_max_vxy_mps == pytest.approx(0.15)
    assert app_cfg.system.safety.wait_recovery_timeout_s == pytest.approx(5.0)

    mission = app_cfg.mission
    assert isinstance(mission, SquareMissionConfig)
    assert mission.mission_type is MissionType.SQUARE_FLIGHT
    assert mission.takeoff_altitude_m == pytest.approx(1.80)
    assert mission.altitude_tolerance_m == pytest.approx(0.10)
    assert mission.square_side_m == pytest.approx(1.50)
    assert mission.xy_tolerance_m == pytest.approx(0.30)
    assert mission.hover_max_vxy_mps == pytest.approx(0.20)
    assert mission.hover_max_vz_mps == pytest.approx(0.10)
    assert mission.hold_duration_s == pytest.approx(60.0)
    assert mission.soft_landing_max_vz_mps == pytest.approx(0.50)
    assert mission.hold_on_return is False
    assert mission.return_point == Vector3D(0.0, 0.0, 1.80)

    assert [wp.name for wp in mission.waypoints] == ["A", "B", "C", "D"]
    assert [wp.position for wp in mission.waypoints] == [
        Vector3D(0.0, 0.0, 1.80),
        Vector3D(1.50, 0.0, 1.80),
        Vector3D(1.50, 1.50, 1.80),
        Vector3D(0.0, 1.50, 1.80),
    ]
    assert all(wp.hold_duration_s == pytest.approx(60.0) for wp in mission.waypoints)


def test_load_official_project2_app_config() -> None:
    app_cfg = ConfigLoader.load_app_config(SYSTEM_YAML, PROJECT2_YAML)

    mission = app_cfg.mission
    assert isinstance(mission, BalloonMissionConfig)
    assert mission.mission_type is MissionType.BALLOON_SEARCH
    assert mission.takeoff_altitude_m == pytest.approx(1.80)
    assert mission.hold_duration_s == pytest.approx(60.0)
    assert mission.target_distance_min_m == pytest.approx(0.0)
    assert mission.target_distance_max_m == pytest.approx(0.05)
    assert mission.retreat_distance_m == pytest.approx(0.50)
    assert mission.target_colors == ("red", "blue")
    assert mission.non_target_colors == ("green", "yellow")
    assert len(mission.color_hsv_ranges["red"]) == 2
    assert mission.estimation.balloon_diameter_m == pytest.approx(0.25)
    assert mission.estimation.camera_to_prop_offset_m == pytest.approx(0.15)


def test_switch_backend_to_dji_android_via_yaml(tmp_path: Path) -> None:
    raw = _load_raw_yaml(SYSTEM_YAML)
    raw["backend"] = "dji_android"
    custom_sys = _write_yaml(tmp_path / "system_dji.yaml", raw)

    app_cfg = ConfigLoader.load_app_config(custom_sys, PROJECT1_YAML)
    assert app_cfg.system.backend is BackendType.DJI_ANDROID


# ---------------------------------------------------------------------------
# Testes dos modelos de dados em core/models.py
# ---------------------------------------------------------------------------


def test_models_helpers() -> None:
    p1 = Vector3D(0.0, 0.0, 1.8)
    p2 = Vector3D(1.5, 2.0, 1.8)
    assert p1.distance_xy(p2) == pytest.approx(2.5)
    assert p1.distance_3d(Vector3D(0.0, 0.0, 0.8)) == pytest.approx(1.0)

    cmd = VelocityCommand.zero(timestamp=100.0)
    assert cmd.vx == 0.0 and cmd.vy == 0.0 and cmd.vz == 0.0 and cmd.yaw_rate == 0.0
    assert cmd.horizontal_speed == 0.0

    tel = Telemetry(
        x=1.0,
        y=2.0,
        z=1.8,
        vx=0.3,
        vy=0.4,
        vz=-0.1,
        roll=0.0,
        pitch=0.0,
        yaw=0.0,
        battery_pct=85.0,
        flight_state=FlightState.FLYING,
        timestamp=100.0,
    )
    assert tel.position == Vector3D(1.0, 2.0, 1.8)
    assert tel.altitude_m == pytest.approx(1.8)
    assert tel.horizontal_speed == pytest.approx(0.5)
    assert tel.vertical_speed == pytest.approx(0.1)
    assert tel.age_s(now=100.25) == pytest.approx(0.25)

    empty_perc = PerceptionResult(timestamp=100.0)
    assert empty_perc.has_target is False

    det = BalloonDetection(
        color="red",
        is_target=True,
        center_x_px=320.0,
        center_y_px=180.0,
        radius_px=40.0,
        area_px=5000.0,
        timestamp=100.0,
    )
    perc_with_target = PerceptionResult(
        timestamp=100.0,
        detections=(det,),
        selected_target=det,
    )
    assert perc_with_target.has_target is True


# ---------------------------------------------------------------------------
# Testes de rejeição de configurações inválidas
# ---------------------------------------------------------------------------


def test_missing_and_malformed_yaml_files(tmp_path: Path) -> None:
    with pytest.raises(ConfigValidationError, match="não encontrado"):
        ConfigLoader.load_system_config(tmp_path / "inexistente.yaml")

    bad_yaml = tmp_path / "malformed.yaml"
    bad_yaml.write_text("backend: [unclosed", encoding="utf-8")
    with pytest.raises(ConfigValidationError, match="Falha ao ler/analisar"):
        ConfigLoader.load_system_config(bad_yaml)

    list_yaml = _write_yaml(tmp_path / "list_root.yaml", ["a", "b"])
    with pytest.raises(ConfigValidationError, match="mapeamento chave-valor"):
        ConfigLoader.load_system_config(list_yaml)


def test_reject_invalid_system_fields(tmp_path: Path) -> None:
    base = _load_raw_yaml(SYSTEM_YAML)

    # Backend inválido
    d = copy.deepcopy(base)
    d["backend"] = "mavsdk"
    with pytest.raises(ConfigValidationError, match="backend inválido"):
        ConfigLoader.load_system_config(_write_yaml(tmp_path / "s1.yaml", d))

    # Booleano passado no lugar de número
    d = copy.deepcopy(base)
    d["loop_hz"] = True
    with pytest.raises(ConfigValidationError, match="numérico"):
        ConfigLoader.load_system_config(_write_yaml(tmp_path / "s2.yaml", d))

    # Heartbeat >= watchdog
    d = copy.deepcopy(base)
    d["network"]["heartbeat_interval_s"] = 0.5
    d["network"]["watchdog_timeout_s"] = 0.5
    with pytest.raises(ConfigValidationError, match="heartbeat_interval_s"):
        ConfigLoader.load_system_config(_write_yaml(tmp_path / "s3.yaml", d))

    # Margem de obstáculo maior que metade da sala
    d = copy.deepcopy(base)
    d["safety"]["safe_volume"]["obstacle_margin_m"] = 2.6
    with pytest.raises(ConfigValidationError, match="insuficiente para obstacle_margin_m"):
        ConfigLoader.load_system_config(_write_yaml(tmp_path / "s4.yaml", d))

    # warning_battery_pct <= min_battery_pct
    d = copy.deepcopy(base)
    d["safety"]["warning_battery_pct"] = 20.0
    with pytest.raises(ConfigValidationError, match="warning_battery_pct"):
        ConfigLoader.load_system_config(_write_yaml(tmp_path / "s5.yaml", d))


def test_reject_cross_constraint_violations(tmp_path: Path) -> None:
    # Altitude de decolagem acima de z_max_m
    raw_p1 = _load_raw_yaml(PROJECT1_YAML)
    raw_p1["takeoff_altitude_m"] = 2.6
    bad_alt = _write_yaml(tmp_path / "p1_alt.yaml", raw_p1)
    with pytest.raises(ConfigValidationError, match="fora do volume seguro vertical"):
        ConfigLoader.load_app_config(SYSTEM_YAML, bad_alt)

    # Waypoint fora da margem segura interna (x_max - margin = 2.0 m)
    raw_p1_wp = _load_raw_yaml(PROJECT1_YAML)
    raw_p1_wp["waypoints"][1]["position"] = [2.2, 0.0, 1.80]
    bad_wp = _write_yaml(tmp_path / "p1_wp.yaml", raw_p1_wp)
    with pytest.raises(ConfigValidationError, match="viola o volume seguro com margem"):
        ConfigLoader.load_app_config(SYSTEM_YAML, bad_wp)

    # approach_max_vxy_mps do Projeto 2 acima de system.safety.max_vxy_mps
    raw_p2 = _load_raw_yaml(PROJECT2_YAML)
    raw_p2["control"]["approach_max_vxy_mps"] = 0.80
    bad_p2 = _write_yaml(tmp_path / "p2_vel.yaml", raw_p2)
    with pytest.raises(ConfigValidationError, match="excede system.safety.max_vxy_mps"):
        ConfigLoader.load_app_config(SYSTEM_YAML, bad_p2)


def test_reject_invalid_project1_fields(tmp_path: Path) -> None:
    base = _load_raw_yaml(PROJECT1_YAML)

    # Waypoints vazios
    d = copy.deepcopy(base)
    d["waypoints"] = []
    with pytest.raises(ConfigValidationError, match="lista não vazia"):
        ConfigLoader.load_mission_config(_write_yaml(tmp_path / "p1_empty.yaml", d))

    # Nome duplicado
    d = copy.deepcopy(base)
    d["waypoints"][1]["name"] = "A"
    with pytest.raises(ConfigValidationError, match="duplicado"):
        ConfigLoader.load_mission_config(_write_yaml(tmp_path / "p1_dup.yaml", d))


def test_reject_invalid_project2_fields(tmp_path: Path) -> None:
    base = _load_raw_yaml(PROJECT2_YAML)

    # Sobreposição de cor alvo e não-alvo
    d = copy.deepcopy(base)
    d["non_target_colors"] = ["red", "yellow"]
    with pytest.raises(ConfigValidationError, match="simultaneamente"):
        ConfigLoader.load_mission_config(_write_yaml(tmp_path / "p2_overlap.yaml", d))

    # Cor declarada sem faixa HSV
    d = copy.deepcopy(base)
    del d["color_hsv_ranges"]["blue"]
    with pytest.raises(ConfigValidationError, match="faixa HSV ausente"):
        ConfigLoader.load_mission_config(_write_yaml(tmp_path / "p2_no_hsv.yaml", d))

    # H fora da faixa [0, 179] do OpenCV
    d = copy.deepcopy(base)
    d["color_hsv_ranges"]["blue"] = [[[100, 120, 70], [200, 255, 255]]]
    with pytest.raises(ConfigValidationError, match="fora da faixa do OpenCV"):
        ConfigLoader.load_mission_config(_write_yaml(tmp_path / "p2_hsv_oob.yaml", d))

    # morph_kernel_size par
    d = copy.deepcopy(base)
    d["perception"]["morph_kernel_size"] = 4
    with pytest.raises(ConfigValidationError, match="inteiro ímpar"):
        ConfigLoader.load_mission_config(_write_yaml(tmp_path / "p2_kernel.yaml", d))

    # target_distance_min_m >= target_distance_max_m
    d = copy.deepcopy(base)
    d["target_distance_min_m"] = 0.05
    d["target_distance_max_m"] = 0.05
    with pytest.raises(ConfigValidationError, match="target_distance_min_m"):
        ConfigLoader.load_mission_config(_write_yaml(tmp_path / "p2_dist.yaml", d))
