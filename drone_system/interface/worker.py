"""Worker Qt (`QThread`) que executa o `MissionManager` sem bloquear a GUI PySide6."""

from __future__ import annotations

import logging
import threading
import time
from typing import Optional

from PySide6.QtCore import QThread, Signal

from core.mission_manager import MissionManager, MissionSnapshot
from core.models import FailureReason

logger = logging.getLogger(__name__)


class MissionWorker(QThread):
    """Thread dedicada para rodar `MissionManager.step()` a `loop_hz` (10 Hz)."""

    snapshot_ready = Signal(object)
    error_occurred = Signal(str)

    def __init__(
        self,
        mission_manager: MissionManager,
        loop_hz: float = 10.0,
        parent=None,
    ) -> None:
        super().__init__(parent)
        self._manager = mission_manager
        self._period_s = 1.0 / max(1.0, float(loop_hz))
        self._stop_event = threading.Event()
        self._manager_lock = threading.RLock()

    @property
    def mission_manager(self) -> MissionManager:
        with self._manager_lock:
            return self._manager

    def replace_mission_manager(self, new_manager: MissionManager) -> None:
        """Substitui a instância de `MissionManager` (usado ao alternar YAML em `INIT`)."""
        with self._manager_lock:
            self._manager = new_manager

    def run(self) -> None:
        """Loop contínuo da malha de controle rodando fora da thread principal do Qt."""
        self._stop_event.clear()
        logger.info("MissionWorker iniciado (%.1f Hz).", 1.0 / self._period_s)

        while not self._stop_event.is_set():
            cycle_start = time.monotonic()
            try:
                with self._manager_lock:
                    manager = self._manager
                snapshot: MissionSnapshot = manager.step()
                self.snapshot_ready.emit(snapshot)
            except Exception as exc:
                logger.exception("Erro na execução do ciclo no MissionWorker.")
                self.error_occurred.emit(str(exc))
                try:
                    with self._manager_lock:
                        self._manager.emergency_abort(
                            reason=f"worker_error: {exc}",
                            failure_reason=FailureReason.INTERNAL_ERROR,
                        )
                except Exception:
                    logger.exception("Falha ao acionar emergency_abort após erro no worker.")

            elapsed = time.monotonic() - cycle_start
            wait_s = max(0.0, self._period_s - elapsed)
            self._stop_event.wait(wait_s)

        logger.info("MissionWorker finalizado.")

    def stop_worker(self, timeout_ms: int = 2500) -> None:
        """Solicita parada segura da thread e aguarda seu encerramento."""
        self._stop_event.set()
        if self.isRunning():
            self.wait(timeout_ms)

    # ------------------------------------------------------------------
    # Encaminhamento thread-safe de comandos do operador
    # ------------------------------------------------------------------

    def start_mission(self) -> bool:
        with self._manager_lock:
            return self._manager.start_mission()

    def emergency_abort(self, reason: str = "operator_emergency_button") -> None:
        with self._manager_lock:
            self._manager.emergency_abort(
                reason=reason,
                failure_reason=FailureReason.OPERATOR_ABORT,
                auto_land=False,
            )

    def request_return(self) -> bool:
        with self._manager_lock:
            return self._manager.request_return()

    def request_soft_landing(self) -> bool:
        with self._manager_lock:
            return self._manager.request_soft_landing()

    def reset_mission(self) -> bool:
        with self._manager_lock:
            return self._manager.reset_mission()
