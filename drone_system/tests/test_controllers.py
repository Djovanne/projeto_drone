"""Testes unitários dos controladores de movimento e limitador (Etapa 5)."""

from __future__ import annotations

import math
from pathlib import Path

import pytest

from control.motion_controllers import (
    ApproachController,
    PositionController,
    VelocityLimiter,
)
from core.config_loader import ConfigLoader
from core.models import (
    BalloonMissionConfig,
    DistanceEstimate,
    DistanceEstimateMethod,
    FlightState,
    SquareMissionConfig,
    Telemetry,
    Vector3D,
    VelocityCommand,
)

PROJECT_ROOT = Path(__file__).resolve().parent.parent


def _make_telemetry(
    *,
    x: float = 0.0,
    y: float = 0.0,
    z: float = 1.80,
    yaw: float = 0.0,
    position_valid: bool = True,
) -> Telemetry:
    return Telemetry(
        x=x,
        y=y,
        z=z,
        vx=0.0,
        vy=0.0,
        vz=0.0,
        roll=0.0,
        pitch=0.0,
        yaw=yaw,
        battery_pct=95.0,
        flight_state=FlightState.HOVERING,
        timestamp=10.0,
        position_valid=position_valid,
    )


def test_velocity_limiter_enforces_yaml_speed_and_accel_limits() -> None:
    sys_cfg = ConfigLoader.load_system_config(PROJECT_ROOT / "config" / "system.yaml")
    limiter = VelocityLimiter.from_safety_config(sys_cfg.safety)

    fast = VelocityCommand(vx=3.0, vy=4.0, vz=2.0, yaw_rate=5.0, timestamp=10.0)
    cruise = limiter.limit(fast, is_approach=False)
    assert cruise.horizontal_speed == pytest.approx(0.45)
    assert cruise.vz == pytest.approx(0.30)
    assert cruise.yaw_rate == pytest.approx(0.60)

    # Slew-rate / aceleração (max_accel = 0.50 m/s², dt = 0.1 s -> delta máx = 0.05 m/s)
    limiter.reset()
    first = limiter.limit(VelocityCommand(vx=0.0, vy=0.0, vz=0.0, timestamp=10.0), dt_s=0.1)
    assert first.vx == pytest.approx(0.0)
    second = limiter.limit(VelocityCommand(vx=0.45, vy=0.0, vz=0.0, timestamp=10.1), dt_s=0.1)
    assert second.vx == pytest.approx(0.05)

    # Modo aproximação final limita a 0,15 m/s
    limiter.reset()
    approach = limiter.limit(fast, is_approach=True)
    assert approach.horizontal_speed == pytest.approx(0.15)
    assert approach.vz == pytest.approx(0.15)


def test_position_controller_uses_yaml_limits_and_handles_invalid_position() -> None:
    app_cfg = ConfigLoader.load_app_config(
        PROJECT_ROOT / "config" / "system.yaml",
        PROJECT_ROOT / "config" / "project1_square.yaml",
    )
    assert isinstance(app_cfg.mission, SquareMissionConfig)
    limiter = VelocityLimiter.from_safety_config(app_cfg.system.safety)
    ctrl = PositionController(app_cfg.mission.control, limiter=limiter)

    tel = _make_telemetry(x=0.0, y=0.0, z=1.80)
    cmd = ctrl.compute(tel, Vector3D(1.50, 0.0, 1.80), is_approach=False)
    assert cmd.vx == pytest.approx(0.45)
    assert cmd.vy == pytest.approx(0.0)

    # Posição inválida -> comando zero imediato
    inv_cmd = ctrl.compute(_make_telemetry(position_valid=False), Vector3D(1.50, 0.0, 1.80))
    assert inv_cmd.vx == 0.0 and inv_cmd.vy == 0.0 and inv_cmd.vz == 0.0


def test_approach_controller_slows_down_near_target_and_rotates_body_frame() -> None:
    app_cfg = ConfigLoader.load_app_config(
        PROJECT_ROOT / "config" / "system.yaml",
        PROJECT_ROOT / "config" / "project2_balloons.yaml",
    )
    assert isinstance(app_cfg.mission, BalloonMissionConfig)
    limiter = VelocityLimiter.from_safety_config(app_cfg.system.safety)
    ctrl = ApproachController(
        gains=app_cfg.mission.control,
        target_distance_min_m=app_cfg.mission.target_distance_min_m,
        target_distance_max_m=app_cfg.mission.target_distance_max_m,
        limiter=limiter,
    )

    # Sem estimativa válida -> pairado (comando zero)
    zero_cmd = ctrl.compute(_make_telemetry(), None)
    assert zero_cmd.horizontal_speed == 0.0

    # Dentro da zona de desaceleração (d = 0.30 m <= 0.40 m) com yaw = +pi/2 (apontando para +Y)
    est_close = DistanceEstimate(
        distance_m=0.30,
        uncertainty_m=0.01,
        valid=True,
        method=DistanceEstimateMethod.APPARENT_SIZE,
        center_offset_x_norm=0.0,
        center_offset_y_norm=0.0,
        timestamp=10.0,
    )
    cmd = ctrl.compute(_make_telemetry(yaw=math.pi / 2.0), est_close)
    assert cmd.horizontal_speed <= 0.15 + 1e-6
    assert abs(cmd.vx) < 1e-6
    assert cmd.vy > 0.0  # Avanço no corpo com yaw=+90° corresponde a +Y no referencial local

    # Se d <= 0 (muito perto / contato), comanda recuo suave negativo em +X (yaw=0)
    est_too_close = DistanceEstimate(
        distance_m=0.0,
        uncertainty_m=0.01,
        valid=True,
        method=DistanceEstimateMethod.BORDER_FALLBACK,
        timestamp=10.1,
    )
    backoff = ctrl.compute(_make_telemetry(yaw=0.0), est_too_close)
    assert backoff.vx < 0.0
