"""Interface gráfica operacional em PySide6 — Enxuta, responsiva e desacoplada.

Exibe:
- Estado atual da FSM e status da conexão (incluindo IP/porta TCP no modo Android).
- Telemetria essencial: posição (x, y, z), altitude, velocidades, bateria e cronômetro de HOLD.
- Feed de câmera ao vivo com overlay de detecção/distância de balões (OpenCV).
- Painel de eventos e alertas recentes.

Controles obrigatórios:
- Seleção de missão (YAML) e botão **Iniciar Missão** (com confirmação).
- Botões **Retorno** e **Pouso Suave**.
- **Botão EMERGÊNCIA / ABORTAR** (vermelho, destaque máximo, **1 clique SEM confirmação**).
"""

from __future__ import annotations

import logging
import math
from pathlib import Path
import sys
from typing import Callable, Optional

import cv2
import numpy as np
from PySide6.QtCore import Qt, Slot
from PySide6.QtGui import QCloseEvent, QImage, QPixmap
from PySide6.QtWidgets import (
    QComboBox,
    QFileDialog,
    QFormLayout,
    QFrame,
    QGroupBox,
    QHBoxLayout,
    QLabel,
    QMainWindow,
    QMessageBox,
    QPlainTextEdit,
    QProgressBar,
    QPushButton,
    QSizePolicy,
    QVBoxLayout,
    QWidget,
)

from communication.tcp_server import get_local_ipv4_addresses
from core.mission_manager import MissionManager, MissionSnapshot
from core.models import AppConfig, BackendType, ConnectionState, SafetySeverity
from core.paths import get_base_dir
from drone.android_bridge.android_bridge_adapter import AndroidBridgeAdapter
from drone.interface import DroneInterface
from interface.worker import MissionWorker
from logging_system.telemetry_logger import TelemetryLogger
from perception.balloon_detector import draw_detections_overlay
from states.events import MissionState

logger = logging.getLogger(__name__)

_STATE_BADGE_COLORS: dict[MissionState, str] = {
    MissionState.INIT: "#455A64",
    MissionState.TAKEOFF: "#1565C0",
    MissionState.SEARCH_OR_MOVE: "#00838F",
    MissionState.APPROACH: "#EF6C00",
    MissionState.HOLD: "#2E7D32",
    MissionState.RETREAT: "#6A1B9A",
    MissionState.WAIT_RECOVERY: "#F9A825",
    MissionState.RETURN: "#0277BD",
    MissionState.SOFT_LANDING: "#00695C",
    MissionState.EMERGENCY_ABORT: "#C62828",
    MissionState.COMPLETED: "#37474F",
}


class DroneControlWindow(QMainWindow):
    """Janela principal operacional da estação de controle do DJI Mini 4 Pro."""

    def __init__(
        self,
        app_config: AppConfig,
        drone: DroneInterface,
        mission_manager: MissionManager,
        *,
        telemetry_logger: Optional[TelemetryLogger] = None,
        mission_reloader: Optional[Callable[[Path], tuple[AppConfig, MissionManager]]] = None,
        available_mission_yamls: Optional[list[Path]] = None,
        confirm_start: bool = True,
        auto_start_worker: bool = True,
        parent: Optional[QWidget] = None,
    ) -> None:
        super().__init__(parent)
        self._app_config = app_config
        self._drone = drone
        self._telemetry_logger = telemetry_logger
        self._mission_reloader = mission_reloader
        self._confirm_start = confirm_start
        self._last_rendered_events: tuple[str, ...] = ()

        self._worker = MissionWorker(
            mission_manager=mission_manager,
            loop_hz=app_config.system.loop_hz,
            parent=self,
        )
        self._worker.snapshot_ready.connect(self.update_from_snapshot)
        self._worker.error_occurred.connect(self._on_worker_error)

        self.setWindowTitle("Estação de Controle e Supervisão — DJI Mini 4 Pro")
        self.setMinimumSize(1080, 680)
        self._build_ui(available_mission_yamls or self._discover_default_mission_yamls())
        self._update_connection_banner(drone.get_connection_state())

        if auto_start_worker:
            self._worker.start()

    @property
    def worker(self) -> MissionWorker:
        """Instância `QThread` executando a malha do `MissionManager`."""
        return self._worker

    # ------------------------------------------------------------------
    # Construção do layout enxuto e operacional
    # ------------------------------------------------------------------

    def _build_ui(self, mission_yamls: list[Path]) -> None:
        central = QWidget(self)
        self.setCentralWidget(central)
        root_layout = QVBoxLayout(central)
        root_layout.setSpacing(10)
        root_layout.setContentsMargins(12, 12, 12, 12)

        # ---- Barra superior: Estado FSM | Conexão / IP | Bateria ----
        header = QFrame()
        header.setFrameShape(QFrame.Shape.StyledPanel)
        header_layout = QHBoxLayout(header)
        header_layout.setContentsMargins(10, 8, 10, 8)
        header_layout.setSpacing(16)

        self.lbl_fsm_state = QLabel("ESTADO: INIT")
        self.lbl_fsm_state.setAlignment(Qt.AlignmentFlag.AlignCenter)
        self.lbl_fsm_state.setMinimumWidth(250)
        self.lbl_fsm_state.setStyleSheet(
            "font-size: 16px; font-weight: bold; color: white; "
            "background-color: #455A64; padding: 8px 14px; border-radius: 6px;"
        )

        self.lbl_connection = QLabel("Conexão: --")
        self.lbl_connection.setStyleSheet("font-size: 13px; font-weight: 600;")
        self.lbl_connection.setTextInteractionFlags(
            Qt.TextInteractionFlag.TextSelectableByMouse
        )

        battery_box = QHBoxLayout()
        battery_box.setSpacing(6)
        self.lbl_battery = QLabel("Bateria: --%")
        self.lbl_battery.setStyleSheet("font-size: 13px; font-weight: 600;")
        self.bar_battery = QProgressBar()
        self.bar_battery.setRange(0, 100)
        self.bar_battery.setValue(0)
        self.bar_battery.setFixedWidth(130)
        self.bar_battery.setTextVisible(True)
        battery_box.addWidget(self.lbl_battery)
        battery_box.addWidget(self.bar_battery)

        header_layout.addWidget(self.lbl_fsm_state)
        header_layout.addWidget(self.lbl_connection, stretch=1)
        header_layout.addLayout(battery_box)
        root_layout.addWidget(header)

        # ---- Área principal: Esquerda (Vídeo + Eventos) | Direita (Telemetria + Controles) ----
        body_layout = QHBoxLayout()
        body_layout.setSpacing(12)
        root_layout.addLayout(body_layout, stretch=1)

        # Coluna esquerda
        left_col = QVBoxLayout()
        left_col.setSpacing(10)
        body_layout.addLayout(left_col, stretch=3)

        video_group = QGroupBox("Câmera ao Vivo (Overlay de Percepção)")
        video_layout = QVBoxLayout(video_group)
        self.lbl_video = QLabel("Aguardando stream de vídeo...")
        self.lbl_video.setAlignment(Qt.AlignmentFlag.AlignCenter)
        self.lbl_video.setMinimumSize(640, 360)
        self.lbl_video.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Expanding)
        self.lbl_video.setStyleSheet(
            "background-color: #181818; color: #CCCCCC; border: 1px solid #444; "
            "font-size: 14px;"
        )
        video_layout.addWidget(self.lbl_video)
        left_col.addWidget(video_group, stretch=3)

        events_group = QGroupBox("Eventos e Alertas Recentes")
        events_layout = QVBoxLayout(events_group)
        self.txt_events = QPlainTextEdit()
        self.txt_events.setReadOnly(True)
        self.txt_events.setMaximumBlockCount(150)
        self.txt_events.setStyleSheet(
            "font-family: Consolas, monospace; font-size: 12px; "
            "background-color: #121212; color: #E0E0E0;"
        )
        events_layout.addWidget(self.txt_events)
        left_col.addWidget(events_group, stretch=1)

        # Coluna direita
        right_col = QVBoxLayout()
        right_col.setSpacing(10)
        body_layout.addLayout(right_col, stretch=2)

        # Telemetria essencial
        tel_group = QGroupBox("Telemetria Essencial (SI)")
        tel_form = QFormLayout(tel_group)
        tel_form.setSpacing(6)
        self.lbl_pos = QLabel("x=0.00  y=0.00  z=0.00 m")
        self.lbl_alt = QLabel("0.00 m")
        self.lbl_vel = QLabel("v_xy=0.00  v_z=0.00 m/s")
        self.lbl_yaw = QLabel("0.0°")
        self.lbl_elapsed = QLabel("0.0 s")
        self.lbl_safety = QLabel("OK")
        self.lbl_safety.setStyleSheet("font-weight: bold; color: #2E7D32;")

        tel_form.addRow("Posição (x, y, z):", self.lbl_pos)
        tel_form.addRow("Altitude:", self.lbl_alt)
        tel_form.addRow("Velocidade:", self.lbl_vel)
        tel_form.addRow("Guinada (yaw):", self.lbl_yaw)
        tel_form.addRow("Tempo de missão:", self.lbl_elapsed)
        tel_form.addRow("Segurança:", self.lbl_safety)
        right_col.addWidget(tel_group)

        # Alvo atual e cronômetro de HOLD
        target_group = QGroupBox("Alvo Atual e Permanência (HOLD 60 s)")
        target_layout = QVBoxLayout(target_group)
        target_form = QFormLayout()
        self.lbl_mission_name = QLabel(self._app_config.mission.name)
        self.lbl_target = QLabel("--")
        self.lbl_distance = QLabel("--")
        self.lbl_progress = QLabel("--")
        target_form.addRow("Missão ativa:", self.lbl_mission_name)
        target_form.addRow("Alvo:", self.lbl_target)
        target_form.addRow("Distância est.:", self.lbl_distance)
        target_form.addRow("Progresso:", self.lbl_progress)
        target_layout.addLayout(target_form)

        self.lbl_hold_timer = QLabel("HOLD: 0.0 / 60.0 s")
        self.lbl_hold_timer.setAlignment(Qt.AlignmentFlag.AlignCenter)
        self.lbl_hold_timer.setStyleSheet(
            "font-size: 18px; font-weight: bold; padding: 4px; color: #1B5E20;"
        )
        self.bar_hold = QProgressBar()
        self.bar_hold.setRange(0, 600)  # décimos de segundo
        self.bar_hold.setValue(0)
        self.bar_hold.setFormat("%p%")
        target_layout.addWidget(self.lbl_hold_timer)
        target_layout.addWidget(self.bar_hold)
        right_col.addWidget(target_group)

        # Seleção de missão YAML e comandos do operador
        ctrl_group = QGroupBox("Controles do Operador")
        ctrl_layout = QVBoxLayout(ctrl_group)
        ctrl_layout.setSpacing(8)

        yaml_row = QHBoxLayout()
        self.combo_mission_yaml = QComboBox()
        current_path = Path(self._app_config.mission_config_path).resolve()
        selected_idx = 0
        for idx, yml in enumerate(mission_yamls):
            resolved = yml.resolve()
            self.combo_mission_yaml.addItem(yml.name, str(resolved))
            if resolved == current_path:
                selected_idx = idx
        if self.combo_mission_yaml.count() == 0:
            self.combo_mission_yaml.addItem(current_path.name, str(current_path))
        self.combo_mission_yaml.setCurrentIndex(selected_idx)
        self.combo_mission_yaml.currentIndexChanged.connect(self._on_yaml_combo_changed)

        self.btn_browse_yaml = QPushButton("YAML...")
        self.btn_browse_yaml.setFixedWidth(72)
        self.btn_browse_yaml.clicked.connect(self._on_browse_yaml_clicked)
        yaml_row.addWidget(self.combo_mission_yaml, stretch=1)
        yaml_row.addWidget(self.btn_browse_yaml)
        ctrl_layout.addLayout(yaml_row)

        self.btn_start = QPushButton("Iniciar Missão")
        self.btn_start.setMinimumHeight(38)
        self.btn_start.setStyleSheet(
            "background-color: #2E7D32; color: white; font-size: 14px; font-weight: bold;"
        )
        self.btn_start.clicked.connect(self._on_start_clicked)
        ctrl_layout.addWidget(self.btn_start)

        nav_row = QHBoxLayout()
        self.btn_return = QPushButton("Retorno")
        self.btn_return.setMinimumHeight(36)
        self.btn_return.setStyleSheet(
            "background-color: #0277BD; color: white; font-weight: bold;"
        )
        self.btn_return.clicked.connect(self._on_return_clicked)

        self.btn_soft_landing = QPushButton("Pouso Suave")
        self.btn_soft_landing.setMinimumHeight(36)
        self.btn_soft_landing.setStyleSheet(
            "background-color: #00695C; color: white; font-weight: bold;"
        )
        self.btn_soft_landing.clicked.connect(self._on_soft_landing_clicked)

        nav_row.addWidget(self.btn_return)
        nav_row.addWidget(self.btn_soft_landing)
        ctrl_layout.addLayout(nav_row)

        # BOTÃO DE EMERGÊNCIA / ABORTAR: 1 clique imediato, SEM janela de confirmação!
        self.btn_emergency = QPushButton("EMERGÊNCIA / ABORTAR")
        self.btn_emergency.setMinimumHeight(58)
        self.btn_emergency.setStyleSheet(
            "QPushButton { background-color: #D32F2F; color: white; font-size: 17px; "
            "font-weight: 900; border: 3px solid #7F0000; border-radius: 6px; }"
            "QPushButton:hover { background-color: #B71C1C; }"
            "QPushButton:pressed { background-color: #7F0000; }"
        )
        self.btn_emergency.clicked.connect(self._on_emergency_clicked)
        ctrl_layout.addWidget(self.btn_emergency)

        right_col.addWidget(ctrl_group)
        right_col.addStretch(1)

    # ------------------------------------------------------------------
    # Atualização reativa a partir do MissionSnapshot (Thread Qt)
    # ------------------------------------------------------------------

    @Slot(object)
    def update_from_snapshot(self, snapshot: MissionSnapshot) -> None:
        """Atualiza todos os widgets a partir de um `MissionSnapshot` imutável."""
        # 1. Badge da FSM
        bg = _STATE_BADGE_COLORS.get(snapshot.state, "#455A64")
        self.lbl_fsm_state.setText(f"ESTADO: {snapshot.state.value}")
        self.lbl_fsm_state.setStyleSheet(
            f"font-size: 16px; font-weight: bold; color: white; "
            f"background-color: {bg}; padding: 8px 14px; border-radius: 6px;"
        )

        # 2. Status da conexão / IP
        self._update_connection_banner(snapshot.connection_state)

        # 3. Telemetria e bateria
        tel = snapshot.telemetry
        if tel is not None:
            self.lbl_pos.setText(f"x={tel.x:+.2f}  y={tel.y:+.2f}  z={tel.z:.2f} m")
            self.lbl_alt.setText(f"{tel.altitude_m:.2f} m")
            self.lbl_vel.setText(
                f"v_xy={tel.horizontal_speed:.2f}  v_z={tel.vz:+.2f} m/s"
            )
            self.lbl_yaw.setText(f"{math.degrees(tel.yaw):+.1f}°")
            bat_int = max(0, min(100, int(round(tel.battery_pct))))
            self.lbl_battery.setText(f"Bateria: {tel.battery_pct:.1f}%")
            self.bar_battery.setValue(bat_int)
        else:
            self.lbl_pos.setText("Sem telemetria")
            self.lbl_alt.setText("--")
            self.lbl_vel.setText("--")
            self.lbl_yaw.setText("--")
            self.lbl_battery.setText("Bateria: --%")
            self.bar_battery.setValue(0)

        self.lbl_elapsed.setText(f"{snapshot.mission_elapsed_s:.1f} s")

        # 4. Segurança
        safety = snapshot.safety_status
        if safety is not None:
            if safety.severity is SafetySeverity.CRITICAL:
                reasons = ", ".join(v.reason.value for v in safety.violations)
                self.lbl_safety.setText(f"CRÍTICO ({reasons})")
                self.lbl_safety.setStyleSheet("font-weight: bold; color: #C62828;")
            elif safety.severity is SafetySeverity.WARNING:
                reasons = ", ".join(v.reason.value for v in safety.violations)
                self.lbl_safety.setText(f"ALERTA ({reasons})")
                self.lbl_safety.setStyleSheet("font-weight: bold; color: #EF6C00;")
            else:
                self.lbl_safety.setText("OK")
                self.lbl_safety.setStyleSheet("font-weight: bold; color: #2E7D32;")

        # 5. Alvo, distância e cronômetro HOLD
        self.lbl_mission_name.setText(snapshot.mission_name)
        if snapshot.target_name:
            color_suffix = f" ({snapshot.target_color})" if snapshot.target_color else ""
            self.lbl_target.setText(f"{snapshot.target_name}{color_suffix}")
        else:
            self.lbl_target.setText("--")

        if snapshot.distance_est_m is not None:
            if snapshot.distance_unc_m is not None:
                self.lbl_distance.setText(
                    f"{snapshot.distance_est_m:.3f} ± {snapshot.distance_unc_m:.3f} m"
                )
            else:
                self.lbl_distance.setText(f"{snapshot.distance_est_m:.3f} m")
        else:
            self.lbl_distance.setText("--")

        prog = snapshot.progress_summary
        if "completed_waypoints" in prog:
            done = len(prog["completed_waypoints"])
            total = prog.get("total_waypoints", 0)
            self.lbl_progress.setText(f"Vértices: {done}/{total} ({', '.join(prog['completed_waypoints']) or '-'})")
        elif "completed_count" in prog:
            self.lbl_progress.setText(f"Balões concluídos: {prog['completed_count']}")

        hold_target = max(1.0, snapshot.hold_target_s)
        self.lbl_hold_timer.setText(f"HOLD: {snapshot.hold_elapsed_s:.1f} / {hold_target:.1f} s")
        self.bar_hold.setMaximum(int(round(hold_target * 10)))
        self.bar_hold.setValue(min(self.bar_hold.maximum(), int(round(snapshot.hold_elapsed_s * 10))))

        # 6. Feed de câmera com overlay de detecção
        if snapshot.latest_frame is not None and isinstance(snapshot.latest_frame.image, np.ndarray):
            self._render_video_frame(snapshot.latest_frame.image, snapshot.perception)

        # 7. Eventos recentes
        if snapshot.recent_events != self._last_rendered_events:
            self._last_rendered_events = snapshot.recent_events
            self.txt_events.setPlainText("\n".join(snapshot.recent_events))
            scrollbar = self.txt_events.verticalScrollBar()
            scrollbar.setValue(scrollbar.maximum())

        # 8. Habilitação de troca de YAML somente em repouso
        can_switch_yaml = snapshot.state in (MissionState.INIT, MissionState.COMPLETED)
        self.combo_mission_yaml.setEnabled(can_switch_yaml)
        self.btn_browse_yaml.setEnabled(can_switch_yaml)
        self.btn_start.setEnabled(can_switch_yaml)

    # ------------------------------------------------------------------
    # Ações dos botões do operador
    # ------------------------------------------------------------------

    @Slot()
    def _on_start_clicked(self) -> None:
        if self._confirm_start:
            reply = QMessageBox.question(
                self,
                "Confirmar Início da Missão",
                f"Deseja iniciar a missão:\n\n{self._app_config.mission.name}\n"
                f"Backend: {self._app_config.system.backend.value}?",
                QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No,
                QMessageBox.StandardButton.No,
            )
            if reply != QMessageBox.StandardButton.Yes:
                return

        if not self._worker.start_mission():
            QMessageBox.warning(
                self,
                "Início Bloqueado",
                "Não foi possível iniciar a missão. Verifique conexão e telemetria.",
            )

    @Slot()
    def _on_return_clicked(self) -> None:
        self._worker.request_return()

    @Slot()
    def _on_soft_landing_clicked(self) -> None:
        self._worker.request_soft_landing()

    @Slot()
    def _on_emergency_clicked(self) -> None:
        """Ação imediata de 1 clique SEM janela de confirmação."""
        self._worker.emergency_abort(reason="operator_emergency_button")

    @Slot(int)
    def _on_yaml_combo_changed(self, index: int) -> None:
        if index < 0:
            return
        yaml_str = self.combo_mission_yaml.itemData(index)
        if not yaml_str:
            return
        self._reload_mission_yaml(Path(yaml_str))

    @Slot()
    def _on_browse_yaml_clicked(self) -> None:
        default_dir = (
            get_base_dir() / "config"
            if getattr(sys, "frozen", False)
            else Path(self._app_config.mission_config_path).resolve().parent
        )
        if not default_dir.exists():
            default_dir = get_base_dir()
        selected, _ = QFileDialog.getOpenFileName(
            self,
            "Selecionar arquivo YAML da missão",
            str(default_dir),
            "Arquivos YAML (*.yaml *.yml)",
        )
        if not selected:
            return
        path = Path(selected).resolve()
        existing_idx = self.combo_mission_yaml.findData(str(path))
        if existing_idx >= 0:
            self.combo_mission_yaml.setCurrentIndex(existing_idx)
        else:
            self.combo_mission_yaml.addItem(path.name, str(path))
            self.combo_mission_yaml.setCurrentIndex(self.combo_mission_yaml.count() - 1)

    @Slot(str)
    def _on_worker_error(self, message: str) -> None:
        logger.error("Erro reportado pelo MissionWorker: %s", message)
        self.txt_events.appendPlainText(f"[ERRO WORKER] {message}")

    # ------------------------------------------------------------------
    # Auxiliares internos
    # ------------------------------------------------------------------

    def _reload_mission_yaml(self, yaml_path: Path) -> None:
        if self._mission_reloader is None:
            return
        if Path(self._app_config.mission_config_path).resolve() == yaml_path.resolve():
            return
        try:
            new_cfg, new_manager = self._mission_reloader(yaml_path)
            self._app_config = new_cfg
            self._worker.replace_mission_manager(new_manager)
            self.lbl_mission_name.setText(new_cfg.mission.name)
            self.txt_events.appendPlainText(f"[CONFIG] Missão carregada: {yaml_path.name}")
        except Exception as exc:
            logger.exception("Falha ao recarregar missão YAML: %s", yaml_path)
            QMessageBox.critical(
                self,
                "Erro de Configuração YAML",
                f"Arquivo inválido ({yaml_path.name}):\n{exc}",
            )

    def _update_connection_banner(self, conn_state: ConnectionState) -> None:
        backend = self._app_config.system.backend
        if backend is BackendType.DJI_ANDROID:
            if isinstance(self._drone, AndroidBridgeAdapter):
                raw_ips = list(self._drone.local_addresses) or get_local_ipv4_addresses()
                port = (
                    self._drone.bound_port
                    if self._drone.bound_port > 0
                    else self._app_config.system.network.port
                )
            else:
                raw_ips = get_local_ipv4_addresses()
                port = self._app_config.system.network.port

            non_loopback = [ip for ip in raw_ips if ip != "127.0.0.1"]
            display_ips = non_loopback if non_loopback else (raw_ips or ["127.0.0.1"])
            endpoints = ", ".join(f"{ip}:{port}" for ip in display_ips)
            self.lbl_connection.setText(
                f"Backend: {backend.value} | Conexão: {conn_state.value} | IP/Porta: {endpoints}"
            )
        else:
            self.lbl_connection.setText(
                f"Backend: {backend.value} | Conexão: {conn_state.value} | IP/Porta: NULL"
            )

    def _render_video_frame(self, frame_bgr: np.ndarray, perception) -> None:
        annotated_bgr = draw_detections_overlay(frame_bgr, perception)
        rgb = cv2.cvtColor(annotated_bgr, cv2.COLOR_BGR2RGB)
        h, w, ch = rgb.shape
        bytes_per_line = ch * w
        qimg = QImage(rgb.data, w, h, bytes_per_line, QImage.Format.Format_RGB888).copy()
        pixmap = QPixmap.fromImage(qimg).scaled(
            self.lbl_video.size(),
            Qt.AspectRatioMode.KeepAspectRatio,
            Qt.TransformationMode.FastTransformation,
        )
        self.lbl_video.setPixmap(pixmap)

    def _discover_default_mission_yamls(self) -> list[Path]:
        if getattr(sys, "frozen", False):
            config_dir = get_base_dir() / "config"
        else:
            mission_parent = Path(self._app_config.mission_config_path).resolve().parent
            config_dir = mission_parent if mission_parent.exists() else (get_base_dir() / "config")
        if not config_dir.exists():
            return [Path(self._app_config.mission_config_path)]
        system_name = Path(self._app_config.system_config_path).name
        candidates = sorted(
            p for p in config_dir.glob("*.yaml") if p.name != system_name
        )
        return candidates or [Path(self._app_config.mission_config_path)]

    def closeEvent(self, event: QCloseEvent) -> None:
        """Encerra com segurança a thread de controle, a conexão do drone e o logger."""
        self._worker.stop_worker()
        try:
            if self._drone.is_connected():
                self._drone.disconnect()
        except Exception:
            logger.exception("Erro ao desconectar drone durante fechamento da janela.")
        if self._telemetry_logger is not None:
            self._telemetry_logger.stop()
        event.accept()
