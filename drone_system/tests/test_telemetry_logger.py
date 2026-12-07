"""Testes do TelemetryLogger assíncrono / não bloqueante (Etapa 4)."""

from __future__ import annotations

import csv
import json
from pathlib import Path

from core.models import (
    ConnectionState,
    FailureReason,
    FlightState,
    LoggingConfig,
    SafetySeverity,
    SafetyStatus,
    SafetyViolation,
    Telemetry,
    VelocityCommand,
)
from logging_system.telemetry_logger import CSV_COLUMNS, TelemetryLogger


def test_telemetry_logger_writes_csv_and_jsonl_non_blocking(tmp_path: Path) -> None:
    cfg = LoggingConfig(
        output_dir=str(tmp_path),
        level="INFO",
        csv_flush_interval_s=0.1,
        save_frames=False,
    )
    logger = TelemetryLogger(cfg, session_prefix="test_stage4")
    csv_path, events_path = logger.start(session_name="unit_session")

    tel = Telemetry(
        x=1.5,
        y=0.0,
        z=1.8,
        vx=0.05,
        vy=0.0,
        vz=0.0,
        roll=0.0,
        pitch=0.0,
        yaw=0.0,
        battery_pct=91.5,
        flight_state=FlightState.HOVERING,
        timestamp=1000.0,
    )
    cmd = VelocityCommand(vx=0.0, vy=0.0, vz=0.0, yaw_rate=0.0, timestamp=1000.0)
    status = SafetyStatus(
        is_safe=True,
        commands_allowed=True,
        severity=SafetySeverity.WARNING,
        violations=(
            SafetyViolation(
                reason=FailureReason.OBSTACLE_TOO_CLOSE,
                severity=SafetySeverity.WARNING,
                message="Perto da parede",
                timestamp=1000.0,
            ),
        ),
        timestamp=1000.0,
    )

    for idx in range(25):
        assert logger.log_cycle(
            timestamp=1000.0 + idx * 0.1,
            mission_elapsed_s=idx * 0.1,
            state="HOLD",
            connection_state=ConnectionState.CONNECTED,
            telemetry=tel,
            command=cmd,
            target_name="balloon_red_1",
            target_color="red",
            distance_est_m=0.035,
            distance_unc_m=0.005,
            distance_method="apparent_size",
            hold_elapsed_s=12.5 + idx * 0.1,
            safety_status=status,
            event="HOLD_TICK" if idx == 0 else "",
        )

    assert logger.log_event(
        "STATE_TRANSITION",
        "APPROACH -> HOLD",
        state="HOLD",
        severity="INFO",
        details={"target": "balloon_red_1"},
    )
    logger.stop()

    assert logger.dropped_records == 0
    assert csv_path.exists()
    assert events_path.exists()

    with csv_path.open("r", encoding="utf-8", newline="") as f:
        rows = list(csv.DictReader(f))

    assert len(rows) == 25
    assert tuple(rows[0].keys()) == CSV_COLUMNS
    assert rows[0]["state"] == "HOLD"
    assert rows[0]["target_name"] == "balloon_red_1"
    assert rows[0]["target_color"] == "red"
    assert float(rows[0]["distance_est_m"]) == 0.035
    assert float(rows[0]["hold_elapsed_s"]) == 12.5
    assert rows[0]["active_violations"] == "obstacle_too_close"

    event_lines = [
        json.loads(line)
        for line in events_path.read_text(encoding="utf-8").splitlines()
        if line.strip()
    ]
    assert len(event_lines) == 1
    assert event_lines[0]["event_type"] == "STATE_TRANSITION"
    assert event_lines[0]["details"]["target"] == "balloon_red_1"
