"""Registro não bloqueante de telemetria (CSV) e eventos estruturados (JSONL).

Utiliza fila em memória (`queue.Queue`) e thread dedicada de escrita em disco para
garantir que o registro de dados jamais bloqueie a malha de controle de 10 Hz
(requisito R08 / Seção 5 de docs/requisitos_missoes.pdf).
"""

from __future__ import annotations

import csv
from datetime import datetime
import json
import logging
from pathlib import Path
import queue
import threading
import time
from typing import Any, Optional, Union

from core.models import (
    ConnectionState,
    LoggingConfig,
    SafetyStatus,
    Telemetry,
    VelocityCommand,
)

logger = logging.getLogger(__name__)

CSV_COLUMNS: tuple[str, ...] = (
    "timestamp",
    "mission_elapsed_s",
    "state",
    "connection_state",
    "x",
    "y",
    "z",
    "vx",
    "vy",
    "vz",
    "yaw",
    "battery_pct",
    "position_valid",
    "cmd_vx",
    "cmd_vy",
    "cmd_vz",
    "cmd_yaw_rate",
    "target_name",
    "target_color",
    "distance_est_m",
    "distance_unc_m",
    "distance_method",
    "hold_elapsed_s",
    "safety_severity",
    "active_violations",
    "event",
)


class TelemetryLogger:
    """Gravador assíncrono (não bloqueante) de telemetria em CSV e eventos em JSONL."""

    def __init__(
        self,
        config: LoggingConfig,
        session_prefix: str = "mission",
        max_queue_size: int = 4096,
    ) -> None:
        self._config = config
        self._session_prefix = session_prefix
        self._queue: queue.Queue[tuple[str, dict[str, Any]]] = queue.Queue(
            maxsize=max_queue_size
        )
        self._stop_event = threading.Event()
        self._writer_thread: Optional[threading.Thread] = None
        self._started = False
        self._dropped_records = 0

        self._output_dir = Path(config.output_dir)
        self._csv_path: Optional[Path] = None
        self._events_path: Optional[Path] = None

    @property
    def csv_path(self) -> Optional[Path]:
        """Caminho do arquivo CSV de telemetria da sessão atual."""
        return self._csv_path

    @property
    def events_path(self) -> Optional[Path]:
        """Caminho do arquivo JSONL de eventos/alertas da sessão atual."""
        return self._events_path

    @property
    def dropped_records(self) -> int:
        """Quantidade de registros descartados por saturação da fila."""
        return self._dropped_records

    def start(self, session_name: Optional[str] = None) -> tuple[Path, Path]:
        """Cria os arquivos de log da sessão e inicia a thread dedicada de escrita."""
        if self._started and self._csv_path is not None and self._events_path is not None:
            return self._csv_path, self._events_path

        self._output_dir.mkdir(parents=True, exist_ok=True)
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
        base_name = session_name or f"{self._session_prefix}_{stamp}"
        self._csv_path = self._output_dir / f"{base_name}_telemetry.csv"
        self._events_path = self._output_dir / f"{base_name}_events.jsonl"

        self._stop_event.clear()
        self._started = True
        self._writer_thread = threading.Thread(
            target=self._writer_loop,
            args=(self._csv_path, self._events_path),
            name="TelemetryLogger-Writer",
            daemon=True,
        )
        self._writer_thread.start()
        logger.info(
            "TelemetryLogger iniciado: csv=%s, events=%s",
            self._csv_path,
            self._events_path,
        )
        return self._csv_path, self._events_path

    def stop(self, timeout_s: float = 3.0) -> None:
        """Drena todos os registros pendentes na fila e fecha os arquivos com segurança."""
        if not self._started:
            return
        self._stop_event.set()
        if (
            self._writer_thread is not None
            and self._writer_thread.is_alive()
            and self._writer_thread is not threading.current_thread()
        ):
            self._writer_thread.join(timeout=timeout_s)
        self._started = False
        logger.info("TelemetryLogger encerrado (descartados=%d).", self._dropped_records)

    def log_cycle(
        self,
        *,
        timestamp: float,
        mission_elapsed_s: float,
        state: str,
        connection_state: ConnectionState,
        telemetry: Optional[Telemetry],
        command: Optional[VelocityCommand],
        target_name: str = "",
        target_color: str = "",
        distance_est_m: Optional[float] = None,
        distance_unc_m: Optional[float] = None,
        distance_method: str = "",
        hold_elapsed_s: float = 0.0,
        safety_status: Optional[SafetyStatus] = None,
        event: str = "",
    ) -> bool:
        """Enfileira uma linha de telemetria CSV sem bloquear o chamador."""
        if not self._started:
            return False

        violations_str = ""
        severity_str = "OK"
        if safety_status is not None:
            severity_str = safety_status.severity.value
            if safety_status.violations:
                violations_str = ";".join(v.reason.value for v in safety_status.violations)

        row: dict[str, Any] = {
            "timestamp": f"{timestamp:.6f}",
            "mission_elapsed_s": f"{mission_elapsed_s:.3f}",
            "state": state,
            "connection_state": connection_state.value,
            "x": f"{telemetry.x:.4f}" if telemetry is not None else "",
            "y": f"{telemetry.y:.4f}" if telemetry is not None else "",
            "z": f"{telemetry.z:.4f}" if telemetry is not None else "",
            "vx": f"{telemetry.vx:.4f}" if telemetry is not None else "",
            "vy": f"{telemetry.vy:.4f}" if telemetry is not None else "",
            "vz": f"{telemetry.vz:.4f}" if telemetry is not None else "",
            "yaw": f"{telemetry.yaw:.4f}" if telemetry is not None else "",
            "battery_pct": f"{telemetry.battery_pct:.2f}" if telemetry is not None else "",
            "position_valid": str(telemetry.position_valid) if telemetry is not None else "",
            "cmd_vx": f"{command.vx:.4f}" if command is not None else "",
            "cmd_vy": f"{command.vy:.4f}" if command is not None else "",
            "cmd_vz": f"{command.vz:.4f}" if command is not None else "",
            "cmd_yaw_rate": f"{command.yaw_rate:.4f}" if command is not None else "",
            "target_name": target_name,
            "target_color": target_color,
            "distance_est_m": f"{distance_est_m:.4f}" if distance_est_m is not None else "",
            "distance_unc_m": f"{distance_unc_m:.4f}" if distance_unc_m is not None else "",
            "distance_method": distance_method,
            "hold_elapsed_s": f"{hold_elapsed_s:.3f}",
            "safety_severity": severity_str,
            "active_violations": violations_str,
            "event": event,
        }
        return self._enqueue("csv", row)

    def log_event(
        self,
        event_type: str,
        message: str,
        *,
        state: str = "",
        severity: str = "INFO",
        details: Optional[dict[str, Any]] = None,
        timestamp: Optional[float] = None,
    ) -> bool:
        """Enfileira um evento estruturado (transição, alerta, falha, comando) sem bloquear."""
        if not self._started:
            return False

        record: dict[str, Any] = {
            "timestamp": time.time() if timestamp is None else float(timestamp),
            "event_type": event_type,
            "severity": severity,
            "state": state,
            "message": message,
            "details": details or {},
        }
        return self._enqueue("event", record)

    # ------------------------------------------------------------------
    # Fila e thread dedicada de escrita
    # ------------------------------------------------------------------

    def _enqueue(self, kind: str, payload: dict[str, Any]) -> bool:
        try:
            self._queue.put_nowait((kind, payload))
            return True
        except queue.Full:
            self._dropped_records += 1
            return False

    def _writer_loop(self, csv_path: Path, events_path: Path) -> None:
        flush_interval = max(0.1, float(self._config.csv_flush_interval_s))
        last_flush = time.monotonic()

        try:
            with (
                csv_path.open("w", newline="", encoding="utf-8") as csv_file,
                events_path.open("w", encoding="utf-8") as events_file,
            ):
                writer = csv.DictWriter(csv_file, fieldnames=CSV_COLUMNS)
                writer.writeheader()
                csv_file.flush()

                while not self._stop_event.is_set() or not self._queue.empty():
                    try:
                        kind, payload = self._queue.get(timeout=0.1)
                    except queue.Empty:
                        now_mono = time.monotonic()
                        if (now_mono - last_flush) >= flush_interval:
                            csv_file.flush()
                            events_file.flush()
                            last_flush = now_mono
                        continue

                    if kind == "csv":
                        writer.writerow(payload)
                    elif kind == "event":
                        events_file.write(json.dumps(payload, ensure_ascii=False) + "\n")

                    now_mono = time.monotonic()
                    if (now_mono - last_flush) >= flush_interval:
                        csv_file.flush()
                        events_file.flush()
                        last_flush = now_mono

                csv_file.flush()
                events_file.flush()
        except OSError:
            logger.exception("Erro de E/S na thread de escrita do TelemetryLogger.")
