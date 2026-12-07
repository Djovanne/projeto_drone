"""Testes automatizados em modo headless da GUI PySide6 e MissionWorker (Etapa 5)."""

from __future__ import annotations

import os
from pathlib import Path
import time

# Garante execução headless do Qt em servidores CI e terminais sem display
os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

from PySide6.QtWidgets import QApplication, QMessageBox
import pytest

from core.config_loader import ConfigLoader
from core.mission_manager import MissionManager
from core.models import BackendType, FailureReason, NetworkConfig, Vector3D
from drone.android_bridge.android_bridge_adapter import AndroidBridgeAdapter
from drone.simulator.drone_simulator import DroneSimulator, SimulatedBalloon
from interface.main_window import DroneControlWindow
from perception.distance_estimator import BalloonPerceptionPipeline
from safety.safety_supervisor import SafetySupervisor
from states.events import MissionState

PROJECT_ROOT = Path(__file__).resolve().parent.parent


@pytest.fixture(scope="module")
def qapp() -> QApplication:
    app = QApplication.instance()
    if app is None:
        app = QApplication([])
    return app


def _process_events_until(app: QApplication, predicate, timeout_s: float = 3.0) -> bool:
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        app.processEvents()
        if predicate():
            return True
        time.sleep(0.02)
    return False


def test_gui_updates_from_qthread_and_one_click_emergency_abort_has_no_popup(
    qapp: QApplication,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    app_cfg = ConfigLoader.load_app_config(
        PROJECT_ROOT / "config" / "system.yaml",
        PROJECT_ROOT / "config" / "project2_balloons.yaml",
    )
    sim = DroneSimulator(
        realtime=True,
        balloons=[
            SimulatedBalloon(
                name="red_gui",
                color="red",
                position=Vector3D(1.0, 0.0, 1.80),
                diameter_m=0.25,
            )
        ],
    )
    sim.connect()

    pipeline = BalloonPerceptionPipeline(app_cfg.mission)
    manager = MissionManager(
        config=app_cfg,
        drone=sim,
        safety_supervisor=SafetySupervisor(app_cfg.system.safety),
        perception_provider=pipeline,
    )

    # Qualquer chamada acidental a QMessageBox.question durante o botão de emergência falhará o teste
    popup_calls: list[str] = []

    def _forbid_popup(*args, **kwargs):
        popup_calls.append("popup_called")
        return QMessageBox.StandardButton.No

    window = DroneControlWindow(
        app_config=app_cfg,
        drone=sim,
        mission_manager=manager,
        confirm_start=False,
        auto_start_worker=True,
    )
    try:
        # Aguarda QThread emitir snapshots e renderizar frame de câmera
        assert _process_events_until(
            qapp,
            lambda: window.lbl_video.pixmap() is not None and not window.lbl_video.pixmap().isNull(),
            timeout_s=3.0,
        )
        assert "INIT" in window.lbl_fsm_state.text()
        assert "100.0%" in window.lbl_battery.text() or "Bateria:" in window.lbl_battery.text()
        assert "Backend: simulation" in window.lbl_connection.text()
        assert "IP/Porta: NULL" in window.lbl_connection.text()

        # Inicia missão pelo botão da GUI
        window.btn_start.click()
        assert _process_events_until(
            qapp,
            lambda: manager.state is MissionState.TAKEOFF,
            timeout_s=2.0,
        )

        # Instala trava de pop-up e aciona botão EMERGÊNCIA / ABORTAR de 1 clique
        monkeypatch.setattr(QMessageBox, "question", _forbid_popup)
        window.btn_emergency.click()

        assert popup_calls == []
        assert manager.state is MissionState.EMERGENCY_ABORT
        assert manager.last_failure_reason is FailureReason.OPERATOR_ABORT

        assert _process_events_until(
            qapp,
            lambda: "EMERGENCY_ABORT" in window.lbl_fsm_state.text(),
            timeout_s=2.0,
        )

        # Após abort manual, botão de Pouso Suave leva a SOFT_LANDING
        window.btn_soft_landing.click()
        assert _process_events_until(
            qapp,
            lambda: manager.state in (MissionState.SOFT_LANDING, MissionState.COMPLETED),
            timeout_s=2.0,
        )
    finally:
        window.close()
        qapp.processEvents()


def test_gui_displays_android_tcp_ip_and_port_banner(qapp: QApplication) -> None:
    from dataclasses import replace

    app_cfg = ConfigLoader.load_app_config(
        PROJECT_ROOT / "config" / "system.yaml",
        PROJECT_ROOT / "config" / "project1_square.yaml",
    )
    net_cfg = NetworkConfig(
        host="127.0.0.1",
        port=0,
        watchdog_timeout_s=0.5,
        connect_timeout_s=2.0,
        heartbeat_interval_s=0.15,
        frame_width=640,
        frame_height=360,
    )
    dji_sys = replace(app_cfg.system, backend=BackendType.DJI_ANDROID, network=net_cfg)
    dji_cfg = replace(app_cfg, system=dji_sys)

    adapter = AndroidBridgeAdapter(net_cfg, announce_console=False)
    assert adapter.connect() is True
    manager = MissionManager(
        config=dji_cfg,
        drone=adapter,
        safety_supervisor=SafetySupervisor(dji_sys.safety),
    )

    window = DroneControlWindow(
        app_config=dji_cfg,
        drone=adapter,
        mission_manager=manager,
        auto_start_worker=False,
    )
    try:
        banner_text = window.lbl_connection.text()
        assert "Backend: dji_android" in banner_text
        assert "Conexão: LISTENING" in banner_text
        assert "IP/Porta:" in banner_text
        assert "NULL" not in banner_text
        assert f":{adapter.bound_port}" in banner_text
        expected_ips = [ip for ip in adapter.local_addresses if ip != "127.0.0.1"] or ["127.0.0.1"]
        assert any(f"{ip}:{adapter.bound_port}" in banner_text for ip in expected_ips)
    finally:
        window.close()
        qapp.processEvents()


def test_gui_yaml_selector_discovers_config_next_to_frozen_exe(
    qapp: QApplication,
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    import shutil
    import sys

    fake_bundle = tmp_path / "Estacao_Drone_PSI3442"
    fake_cfg_dir = fake_bundle / "config"
    fake_cfg_dir.mkdir(parents=True)
    for fname in ("system.yaml", "project1_square.yaml", "project2_balloons.yaml"):
        shutil.copy2(PROJECT_ROOT / "config" / fname, fake_cfg_dir / fname)

    monkeypatch.setattr(sys, "frozen", True, raising=False)
    monkeypatch.setattr(sys, "executable", str(fake_bundle / "EstacaoDrone.exe"))
    monkeypatch.chdir(tmp_path)

    app_cfg = ConfigLoader.load_app_config(
        fake_cfg_dir / "system.yaml",
        fake_cfg_dir / "project1_square.yaml",
    )
    sim = DroneSimulator(realtime=False)
    sim.connect()
    manager = MissionManager(
        config=app_cfg,
        drone=sim,
        safety_supervisor=SafetySupervisor(app_cfg.system.safety),
    )

    window = DroneControlWindow(
        app_config=app_cfg,
        drone=sim,
        mission_manager=manager,
        auto_start_worker=False,
    )
    try:
        items = [
            window.combo_mission_yaml.itemText(i)
            for i in range(window.combo_mission_yaml.count())
        ]
        assert items == ["project1_square.yaml", "project2_balloons.yaml"]
    finally:
        window.close()
        qapp.processEvents()
