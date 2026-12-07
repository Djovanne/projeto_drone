"""Testes integrados finais da Etapa 6: alternância via YAML, OpenCV E2E e TCP mockado."""

from __future__ import annotations

import csv
from pathlib import Path
import socket
import time

import pytest
import yaml

from communication.mock_android_client import MockAndroidClient
from core.models import BackendType
from drone.android_bridge.android_bridge_adapter import AndroidBridgeAdapter
from drone.simulator.drone_simulator import DroneSimulator
import main as app_main
from missions.balloon_search import BalloonSearchMission
from missions.square_flight import SquareFlightMission
from states.events import MissionState

PROJECT_ROOT = Path(__file__).resolve().parent.parent
SYSTEM_YAML = PROJECT_ROOT / "config" / "system.yaml"
PROJECT1_YAML = PROJECT_ROOT / "config" / "project1_square.yaml"
PROJECT2_YAML = PROJECT_ROOT / "config" / "project2_balloons.yaml"


def _get_free_tcp_port() -> int:
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
        s.bind(("127.0.0.1", 0))
        return int(s.getsockname()[1])


def _make_temp_system_yaml(tmp_path: Path, backend: str, port: int | None = None) -> Path:
    raw = yaml.safe_load(SYSTEM_YAML.read_text(encoding="utf-8"))
    raw["backend"] = backend
    raw["network"]["host"] = "127.0.0.1"
    raw["network"]["port"] = _get_free_tcp_port() if port is None else port
    raw["logging"]["output_dir"] = str(tmp_path / f"logs_{backend}")
    out = tmp_path / f"system_{backend}.yaml"
    out.write_text(yaml.safe_dump(raw, sort_keys=False), encoding="utf-8")
    return out


def test_switch_project1_and_project2_via_yaml_in_simulator(tmp_path: Path) -> None:
    sys_yaml = _make_temp_system_yaml(tmp_path, backend="simulation")

    # 1. Projeto 1 via YAML
    ctx1 = app_main.build_application_components(
        sys_yaml,
        PROJECT1_YAML,
        realtime_sim=False,
        announce_console=False,
    )
    try:
        assert isinstance(ctx1.drone, DroneSimulator)
        assert isinstance(ctx1.mission_manager.strategy, SquareFlightMission)
        assert ctx1.mission_manager.start_mission() is True

        for _ in range(120):
            ctx1.drone.step(0.1)
            tel = ctx1.drone.get_telemetry()
            assert tel is not None
            ctx1.mission_manager.step(now_wall_s=tel.timestamp)

        assert ctx1.mission_manager.state in (
            MissionState.SEARCH_OR_MOVE,
            MissionState.APPROACH,
            MissionState.HOLD,
        )
    finally:
        app_main.shutdown_application(ctx1)

    assert ctx1.telemetry_logger.csv_path is not None and ctx1.telemetry_logger.csv_path.exists()
    with ctx1.telemetry_logger.csv_path.open("r", encoding="utf-8", newline="") as f:
        p1_rows = list(csv.DictReader(f))
    assert len(p1_rows) >= 100
    assert any(r["target_name"] == "A" for r in p1_rows)

    # 2. Projeto 2 via YAML (com percepção OpenCV real rodando nos frames do simulador!)
    ctx2 = app_main.build_application_components(
        sys_yaml,
        PROJECT2_YAML,
        realtime_sim=False,
        announce_console=False,
    )
    try:
        assert isinstance(ctx2.drone, DroneSimulator)
        assert isinstance(ctx2.mission_manager.strategy, BalloonSearchMission)
        assert ctx2.mission_manager.start_mission() is True

        saw_approach_or_hold = False
        for _ in range(260):
            ctx2.drone.step(0.1)
            tel = ctx2.drone.get_telemetry()
            assert tel is not None
            snap = ctx2.mission_manager.step(now_wall_s=tel.timestamp)
            if snap.state in (MissionState.APPROACH, MissionState.HOLD):
                saw_approach_or_hold = True
            if snap.state is MissionState.HOLD:
                break

        assert saw_approach_or_hold is True
    finally:
        app_main.shutdown_application(ctx2)

    assert ctx2.telemetry_logger.csv_path is not None and ctx2.telemetry_logger.csv_path.exists()
    with ctx2.telemetry_logger.csv_path.open("r", encoding="utf-8", newline="") as f:
        p2_rows = list(csv.DictReader(f))
    assert len(p2_rows) >= 50
    assert any(r["target_color"] == "red" and r["distance_est_m"] != "" for r in p2_rows)


def test_switch_project1_and_project2_via_yaml_over_mock_android_tcp(tmp_path: Path) -> None:
    # Valida Projeto 1 e Projeto 2 alternados apenas pelo YAML da missão sobre TCP real
    for idx, (mission_yaml, expected_cls) in enumerate(
        (
            (PROJECT1_YAML, SquareFlightMission),
            (PROJECT2_YAML, BalloonSearchMission),
        )
    ):
        sys_yaml = _make_temp_system_yaml(tmp_path, backend="dji_android")
        ctx = app_main.build_application_components(
            sys_yaml,
            mission_yaml,
            announce_console=False,
        )
        client: MockAndroidClient | None = None
        try:
            assert ctx.app_config.system.backend is BackendType.DJI_ANDROID
            assert isinstance(ctx.drone, AndroidBridgeAdapter)
            assert isinstance(ctx.mission_manager.strategy, expected_cls)

            client = MockAndroidClient(
                host="127.0.0.1",
                port=ctx.drone.bound_port,
                telemetry_hz=20.0,
                video_hz=15.0,
                with_balloons=True,
            )
            assert client.connect(timeout_s=3.0) is True
            assert ctx.drone.wait_for_android_client(timeout_s=3.0) is True
            assert ctx.mission_manager.start_mission() is True

            # Roda malha real a 10 Hz por ~3.5 s recebendo telemetria e JPEG via TCP
            deadline = time.monotonic() + 3.5
            while time.monotonic() < deadline:
                snap = ctx.mission_manager.step()
                if (
                    isinstance(ctx.mission_manager.strategy, BalloonSearchMission)
                    and snap.perception is not None
                    and snap.perception.has_target
                    and snap.state in (MissionState.APPROACH, MissionState.HOLD)
                ):
                    break
                if (
                    isinstance(ctx.mission_manager.strategy, SquareFlightMission)
                    and snap.state in (MissionState.APPROACH, MissionState.HOLD)
                ):
                    break
                time.sleep(0.05)

            assert ctx.mission_manager.state is not MissionState.INIT
            assert ctx.mission_manager.state is not MissionState.EMERGENCY_ABORT
        finally:
            if client is not None:
                client.disconnect()
            app_main.shutdown_application(ctx)

        assert ctx.telemetry_logger.csv_path is not None and ctx.telemetry_logger.csv_path.exists()
        with ctx.telemetry_logger.csv_path.open("r", encoding="utf-8", newline="") as f:
            rows = list(csv.DictReader(f))
        assert len(rows) > 0


def test_main_cli_parsing_and_invalid_yaml_exit_code(tmp_path: Path) -> None:
    parser = app_main.build_arg_parser()
    args = parser.parse_args(
        ["--config", "config/project2_balloons.yaml", "--system", "config/system.yaml"]
    )
    assert args.config == Path("config/project2_balloons.yaml")
    assert args.system == Path("config/system.yaml")

    bad_yaml = tmp_path / "invalid.yaml"
    bad_yaml.write_text("mission_type: unknown_type\n", encoding="utf-8")
    exit_code = app_main.main(["--config", str(bad_yaml), "--system", str(SYSTEM_YAML)])
    assert exit_code == 2


def test_frozen_exe_resolves_config_and_logs_next_to_executable(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    import shutil
    import sys

    from core.paths import get_base_dir

    fake_bundle = tmp_path / "Estacao_Drone_PSI3442"
    fake_cfg_dir = fake_bundle / "config"
    fake_cfg_dir.mkdir(parents=True)
    for fname in ("system.yaml", "project1_square.yaml", "project2_balloons.yaml"):
        shutil.copy2(PROJECT_ROOT / "config" / fname, fake_cfg_dir / fname)

    fake_exe = fake_bundle / "EstacaoDrone.exe"
    monkeypatch.setattr(sys, "frozen", True, raising=False)
    monkeypatch.setattr(sys, "executable", str(fake_exe))
    monkeypatch.chdir(tmp_path)  # CWD diferente da pasta do .exe

    assert get_base_dir() == fake_bundle.resolve()

    ctx = app_main.build_application_components(
        Path("config/system.yaml"),
        Path("config/project1_square.yaml"),
        realtime_sim=False,
        announce_console=False,
    )
    try:
        assert Path(ctx.app_config.system_config_path) == (fake_cfg_dir / "system.yaml").resolve()
        assert Path(ctx.app_config.mission_config_path) == (
            fake_cfg_dir / "project1_square.yaml"
        ).resolve()
        assert Path(ctx.app_config.system.logging.output_dir) == (fake_bundle / "logs").resolve()
        assert ctx.telemetry_logger.csv_path is not None
        assert ctx.telemetry_logger.csv_path.parent == (fake_bundle / "logs").resolve()
    finally:
        app_main.shutdown_application(ctx)
