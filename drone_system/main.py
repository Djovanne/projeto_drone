"""Ponto de entrada principal da aplicação de controle e supervisão — DJI Mini 4 Pro.

Responsável por:
1. Ler argumentos de linha de comando (`--config`, `--system`, `--backend`, `--headless`).
2. Carregar e validar as configurações YAML via `ConfigLoader`.
3. Instanciar o backend selecionado (`simulation` ou `dji_android`), `SafetySupervisor`,
   `TelemetryLogger`, `BalloonPerceptionPipeline` (quando aplicável) e `MissionManager`.
4. Abrir a interface gráfica operacional em PySide6 (com `MissionWorker` em `QThread`)
   ou executar em modo headless para validações automatizadas.
5. Encerrar todos os serviços, rede TCP e arquivos de log de forma segura.

Exemplos de uso:
    .venv\\Scripts\\python.exe main.py --config config/project1_square.yaml
    .venv\\Scripts\\python.exe main.py --config config/project2_balloons.yaml --system config/system.yaml
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass, replace
import logging
from pathlib import Path
import signal
import sys
import time
from typing import Optional

from core.config_loader import ConfigLoader, ConfigValidationError
from core.mission_manager import MissionManager
from core.models import (
    AppConfig,
    BackendType,
    BalloonMissionConfig,
    Vector3D,
)
from core.paths import get_base_dir, resolve_app_path
from drone.factory import create_drone
from drone.interface import DroneInterface
from drone.simulator.drone_simulator import DroneSimulator, SimulatedBalloon
from logging_system.telemetry_logger import TelemetryLogger
from perception.distance_estimator import BalloonPerceptionPipeline
from safety.safety_supervisor import SafetySupervisor
from states.events import MissionState

logger = logging.getLogger(__name__)

DEFAULT_SYSTEM_YAML = Path("config/system.yaml")
DEFAULT_MISSION_YAML = Path("config/project1_square.yaml")


def _default_system_yaml_path() -> Path:
    return get_base_dir() / DEFAULT_SYSTEM_YAML


def _default_mission_yaml_path() -> Path:
    return get_base_dir() / DEFAULT_MISSION_YAML


def _notify_startup_error(title: str, message: str, *, headless: bool) -> None:
    if sys.stderr is not None:
        print(f"[{title}] {message}", file=sys.stderr)
    if getattr(sys, "frozen", False) and not headless:
        try:
            from PySide6.QtWidgets import QApplication, QMessageBox

            qt_app = QApplication.instance() or QApplication(sys.argv)
            _ = qt_app
            QMessageBox.critical(None, title, message)
        except Exception:
            pass


@dataclass
class ApplicationContext:
    """Conjunto de componentes inicializados e prontos para execução."""

    app_config: AppConfig
    drone: DroneInterface
    safety_supervisor: SafetySupervisor
    telemetry_logger: TelemetryLogger
    mission_manager: MissionManager


def default_simulated_balloons() -> list[SimulatedBalloon]:
    """Cenário padrão de balões no simulador offline para demonstração do Projeto 2."""
    return [
        SimulatedBalloon(
            name="balloon_red_demo",
            color="red",
            position=Vector3D(1.10, 0.0, 1.80),
            diameter_m=0.25,
        ),
        SimulatedBalloon(
            name="balloon_green_nontarget",
            color="green",
            position=Vector3D(0.95, 0.55, 1.80),
            diameter_m=0.25,
        ),
    ]


def configure_logging(level_name: str) -> None:
    """Configura logging estruturado no console de acordo com `system.yaml`."""
    level = getattr(logging, level_name.upper(), logging.INFO)
    logging.basicConfig(
        level=level,
        format="%(asctime)s [%(levelname)s] %(name)s: %(message)s",
        datefmt="%H:%M:%S",
        force=True,
    )


def build_mission_manager(
    app_config: AppConfig,
    drone: DroneInterface,
    telemetry_logger: TelemetryLogger,
) -> tuple[SafetySupervisor, MissionManager]:
    """Constrói `SafetySupervisor`, pipeline de percepção opcional e `MissionManager`."""
    safety = SafetySupervisor(app_config.system.safety)
    perception_provider = (
        BalloonPerceptionPipeline(app_config.mission)
        if isinstance(app_config.mission, BalloonMissionConfig)
        else None
    )
    manager = MissionManager(
        config=app_config,
        drone=drone,
        safety_supervisor=safety,
        telemetry_logger=telemetry_logger,
        perception_provider=perception_provider,
    )
    return safety, manager


def build_application_components(
    system_config_path: Path,
    mission_config_path: Path,
    *,
    backend_override: Optional[str] = None,
    realtime_sim: bool = True,
    announce_console: bool = True,
) -> ApplicationContext:
    """Carrega YAMLs validados e instancia todos os módulos do sistema."""
    resolved_system_path = resolve_app_path(system_config_path)
    resolved_mission_path = resolve_app_path(mission_config_path)
    app_config = ConfigLoader.load_app_config(resolved_system_path, resolved_mission_path)

    # Garante que `logs/` relativo seja gravado na mesma pasta do `.exe` (ou raiz do projeto)
    raw_log_dir = Path(app_config.system.logging.output_dir)
    if not raw_log_dir.is_absolute():
        resolved_log_dir = str((get_base_dir() / raw_log_dir).resolve())
        app_config = replace(
            app_config,
            system=replace(
                app_config.system,
                logging=replace(app_config.system.logging, output_dir=resolved_log_dir),
            ),
        )

    if backend_override is not None:
        override_enum = BackendType(backend_override)
        app_config = replace(
            app_config,
            system=replace(app_config.system, backend=override_enum),
        )

    configure_logging(app_config.system.logging.level)

    sim_balloons = (
        default_simulated_balloons()
        if (
            app_config.system.backend is BackendType.SIMULATION
            and isinstance(app_config.mission, BalloonMissionConfig)
        )
        else None
    )

    drone = create_drone(
        app_config.system,
        app_config.mission,
        realtime_sim=realtime_sim,
        simulated_balloons=sim_balloons,
        announce_console=announce_console,
    )
    if not drone.connect():
        raise RuntimeError(
            f"Não foi possível inicializar o backend '{app_config.system.backend.value}'."
        )

    prefix = app_config.mission.mission_type.value
    telemetry_logger = TelemetryLogger(app_config.system.logging, session_prefix=prefix)
    telemetry_logger.start()

    safety, manager = build_mission_manager(app_config, drone, telemetry_logger)
    return ApplicationContext(
        app_config=app_config,
        drone=drone,
        safety_supervisor=safety,
        telemetry_logger=telemetry_logger,
        mission_manager=manager,
    )


def shutdown_application(ctx: ApplicationContext) -> None:
    """Encerra malha, drone e gravador de logs com segurança."""
    try:
        ctx.mission_manager.stop_loop()
    except Exception:
        logger.exception("Erro ao parar loop do MissionManager.")

    try:
        if ctx.drone.is_connected():
            ctx.drone.disconnect()
    except Exception:
        logger.exception("Erro ao desconectar backend do drone.")

    try:
        ctx.telemetry_logger.stop()
    except Exception:
        logger.exception("Erro ao encerrar TelemetryLogger.")


def run_gui(ctx: ApplicationContext) -> int:
    """Abre a interface gráfica PySide6 pronta para operação."""
    from PySide6.QtWidgets import QApplication

    from interface.main_window import DroneControlWindow

    qt_app = QApplication.instance()
    if qt_app is None:
        qt_app = QApplication(sys.argv)

    def _reload_mission(new_mission_yaml: Path) -> tuple[AppConfig, MissionManager]:
        new_cfg = ConfigLoader.load_app_config(
            ctx.app_config.system_config_path,
            new_mission_yaml,
        )
        # Mantém backend efetivo da sessão atual
        new_cfg = replace(
            new_cfg,
            system=replace(new_cfg.system, backend=ctx.app_config.system.backend),
        )
        if isinstance(ctx.drone, DroneSimulator):
            if isinstance(new_cfg.mission, BalloonMissionConfig):
                ctx.drone.set_balloons(default_simulated_balloons())
            else:
                ctx.drone.set_balloons([])

        new_safety, new_manager = build_mission_manager(
            new_cfg,
            ctx.drone,
            ctx.telemetry_logger,
        )
        ctx.app_config = new_cfg
        ctx.safety_supervisor = new_safety
        ctx.mission_manager = new_manager
        return new_cfg, new_manager

    window = DroneControlWindow(
        app_config=ctx.app_config,
        drone=ctx.drone,
        mission_manager=ctx.mission_manager,
        telemetry_logger=ctx.telemetry_logger,
        mission_reloader=_reload_mission,
    )
    window.show()

    # Permite encerrar com Ctrl+C no terminal mesmo com loop Qt ativo
    signal.signal(signal.SIGINT, lambda *_: window.close())
    return int(qt_app.exec())


def run_headless(
    ctx: ApplicationContext,
    *,
    auto_start: bool = True,
    max_duration_s: float = 10.0,
) -> int:
    """Executa o sistema sem GUI (útil para validação em terminal e scripts)."""
    if auto_start:
        if ctx.app_config.system.backend is BackendType.DJI_ANDROID:
            logger.info("Aguardando conexão do aplicativo Android via TCP...")
            deadline = time.monotonic() + ctx.app_config.system.network.connect_timeout_s
            while time.monotonic() < deadline and not ctx.drone.is_communication_healthy():
                time.sleep(0.05)

        if not ctx.mission_manager.start_mission():
            logger.error("Não foi possível iniciar a missão em modo headless.")
            return 1

    period = 1.0 / max(1.0, ctx.app_config.system.loop_hz)
    deadline = time.monotonic() + max(0.2, float(max_duration_s))

    try:
        while time.monotonic() < deadline:
            t0 = time.monotonic()
            snap = ctx.mission_manager.step()
            if snap.state is MissionState.COMPLETED:
                logger.info("Missão concluída em modo headless.")
                break
            elapsed = time.monotonic() - t0
            time.sleep(max(0.0, period - elapsed))
    except KeyboardInterrupt:
        logger.warning("Interrupção por teclado; acionando emergency_abort.")
        ctx.mission_manager.emergency_abort("keyboard_interrupt")
    finally:
        shutdown_application(ctx)

    return 0


def build_arg_parser() -> argparse.ArgumentParser:
    """Constrói parser CLI oficial da aplicação."""
    parser = argparse.ArgumentParser(
        description=(
            "Aplicação modular de controle e supervisão do DJI Mini 4 Pro "
            "(Projeto 1: Voo Quadrado | Projeto 2: Busca de Balões)."
        )
    )
    parser.add_argument(
        "--config",
        type=Path,
        default=None,
        help="Caminho do arquivo YAML da missão (padrão: <base>/config/project1_square.yaml).",
    )
    parser.add_argument(
        "--system",
        type=Path,
        default=None,
        help="Caminho do arquivo YAML global do sistema (padrão: <base>/config/system.yaml).",
    )
    parser.add_argument(
        "--backend",
        choices=[b.value for b in BackendType],
        default=None,
        help="Opcional: sobrescreve o backend do system.yaml ('simulation' ou 'dji_android').",
    )
    parser.add_argument(
        "--headless",
        action="store_true",
        help="Executa sem abrir a janela PySide6 (modo terminal/validação).",
    )
    parser.add_argument(
        "--auto-start",
        action="store_true",
        help="No modo --headless, inicia a missão automaticamente.",
    )
    parser.add_argument(
        "--max-duration",
        type=float,
        default=10.0,
        help="Duração máxima em segundos no modo --headless (padrão: 10.0).",
    )
    return parser


def main(argv: Optional[list[str]] = None) -> int:
    """Ponto de entrada CLI."""
    args = build_arg_parser().parse_args(argv)
    system_path = _default_system_yaml_path() if args.system is None else args.system
    mission_path = _default_mission_yaml_path() if args.config is None else args.config

    try:
        ctx = build_application_components(
            system_config_path=system_path,
            mission_config_path=mission_path,
            backend_override=args.backend,
            announce_console=(sys.stdout is not None),
        )
    except ConfigValidationError as exc:
        _notify_startup_error("ERRO DE CONFIGURAÇÃO YAML", str(exc), headless=args.headless)
        return 2
    except Exception as exc:
        _notify_startup_error("ERRO DE INICIALIZAÇÃO", str(exc), headless=args.headless)
        return 1

    if args.headless:
        return run_headless(
            ctx,
            auto_start=args.auto_start or True,
            max_duration_s=args.max_duration,
        )

    try:
        return run_gui(ctx)
    finally:
        shutdown_application(ctx)


if __name__ == "__main__":
    raise SystemExit(main())
