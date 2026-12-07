"""Controladores de movimento desacoplados para posição, aproximação e limitação.

- `VelocityLimiter`: aplica limites de velocidade horizontal, vertical, guinada e
  opcionalmente taxa de variação (aceleração máxima) configurados no YAML.
- `PositionController`: controle proporcional de posição/waypoints para o Projeto 1.
- `ApproachController`: controle proporcional visual para aproximação de balões no
  Projeto 2, com desaceleração automática perto do alvo e comando zero se o estado
  estimado for inválido.
"""

from __future__ import annotations

import math
from typing import Optional

from core.models import (
    BalloonControlConfig,
    DistanceEstimate,
    SafetyConfig,
    SquareControlConfig,
    Telemetry,
    Vector3D,
    VelocityCommand,
)


class VelocityLimiter:
    """Limitador de velocidade e aceleração (slew-rate) baseado nos limites do YAML."""

    def __init__(
        self,
        max_vxy_mps: float = 0.45,
        max_vz_mps: float = 0.30,
        approach_max_vxy_mps: float = 0.15,
        approach_max_vz_mps: float = 0.15,
        max_yaw_rate_radps: float = 0.60,
        max_accel_mps2: float = 0.50,
    ) -> None:
        self._max_vxy = float(max_vxy_mps)
        self._max_vz = float(max_vz_mps)
        self._approach_max_vxy = float(approach_max_vxy_mps)
        self._approach_max_vz = float(approach_max_vz_mps)
        self._max_yaw_rate = float(max_yaw_rate_radps)
        self._max_accel = float(max_accel_mps2)
        self._prev_cmd: Optional[VelocityCommand] = None

    @classmethod
    def from_safety_config(cls, safety: SafetyConfig) -> VelocityLimiter:
        """Constrói o limitador diretamente a partir de `SafetyConfig` (`system.yaml`)."""
        return cls(
            max_vxy_mps=safety.max_vxy_mps,
            max_vz_mps=safety.max_vz_mps,
            approach_max_vxy_mps=safety.approach_max_vxy_mps,
            approach_max_vz_mps=safety.approach_max_vz_mps,
            max_yaw_rate_radps=safety.max_yaw_rate_radps,
            max_accel_mps2=safety.max_accel_mps2,
        )

    def reset(self) -> None:
        """Limpa o último comando armazenado (ex.: após `emergency_hover` ou troca de estado)."""
        self._prev_cmd = None

    def limit(
        self,
        cmd: VelocityCommand,
        *,
        is_approach: bool = False,
        dt_s: Optional[float] = None,
    ) -> VelocityCommand:
        """Aplica saturação de velocidade (cruzeiro/aproximação) e limite de aceleração."""
        max_vxy = self._approach_max_vxy if is_approach else self._max_vxy
        max_vz = self._approach_max_vz if is_approach else self._max_vz

        vx, vy = float(cmd.vx), float(cmd.vy)
        horiz = math.hypot(vx, vy)
        if horiz > max_vxy and horiz > 1e-9:
            scale = max_vxy / horiz
            vx *= scale
            vy *= scale

        vz = max(-max_vz, min(max_vz, float(cmd.vz)))
        yaw_rate = max(-self._max_yaw_rate, min(self._max_yaw_rate, float(cmd.yaw_rate)))

        if dt_s is not None and dt_s > 0.0 and self._prev_cmd is not None:
            max_dv = self._max_accel * float(dt_s)
            vx = self._slew(self._prev_cmd.vx, vx, max_dv)
            vy = self._slew(self._prev_cmd.vy, vy, max_dv)
            vz = self._slew(self._prev_cmd.vz, vz, max_dv)

        limited = VelocityCommand(
            vx=vx,
            vy=vy,
            vz=vz,
            yaw_rate=yaw_rate,
            timestamp=cmd.timestamp,
        )
        self._prev_cmd = limited
        return limited

    @staticmethod
    def _slew(previous: float, target: float, max_delta: float) -> float:
        delta = target - previous
        if abs(delta) <= max_delta:
            return target
        return previous + math.copysign(max_delta, delta)


class PositionController:
    """Controlador proporcional de posição 3D e guinada para navegação entre waypoints."""

    def __init__(
        self,
        gains: SquareControlConfig,
        limiter: Optional[VelocityLimiter] = None,
    ) -> None:
        self._gains = gains
        self._limiter = limiter if limiter is not None else VelocityLimiter()

    @property
    def limiter(self) -> VelocityLimiter:
        return self._limiter

    def reset(self) -> None:
        self._limiter.reset()

    def compute(
        self,
        telemetry: Telemetry,
        target: Vector3D,
        *,
        is_approach: bool = False,
        target_yaw: Optional[float] = None,
        dt_s: Optional[float] = None,
    ) -> VelocityCommand:
        """Calcula comando de velocidade para convergir até `target` respeitando limites."""
        if not telemetry.position_valid:
            self._limiter.reset()
            return VelocityCommand.zero(telemetry.timestamp)

        ex = target.x - telemetry.x
        ey = target.y - telemetry.y
        ez = target.z - telemetry.z

        vx = self._gains.kp_xy * ex
        vy = self._gains.kp_xy * ey
        vz = self._gains.kp_z * ez

        yaw_rate = 0.0
        if target_yaw is not None:
            yaw_err = (target_yaw - telemetry.yaw + math.pi) % (2.0 * math.pi) - math.pi
            yaw_rate = self._gains.kp_yaw * yaw_err

        raw = VelocityCommand(
            vx=vx,
            vy=vy,
            vz=vz,
            yaw_rate=yaw_rate,
            timestamp=telemetry.timestamp,
        )
        return self._limiter.limit(raw, is_approach=is_approach, dt_s=dt_s)

    def compute_station_keeping(
        self,
        telemetry: Telemetry,
        target: Vector3D,
        *,
        deadband_xy_m: float = 0.05,
        deadband_z_m: float = 0.03,
    ) -> VelocityCommand:
        """Correção suave com banda morta para permanecer estável durante `HOLD` (T01)."""
        if not telemetry.position_valid:
            return VelocityCommand.zero(telemetry.timestamp)

        ex = target.x - telemetry.x
        ey = target.y - telemetry.y
        ez = target.z - telemetry.z
        if math.hypot(ex, ey) < deadband_xy_m and abs(ez) < deadband_z_m:
            return VelocityCommand.zero(telemetry.timestamp)

        raw = VelocityCommand(
            vx=max(-0.10, min(0.10, ex * 0.5)),
            vy=max(-0.10, min(0.10, ey * 0.5)),
            vz=max(-0.05, min(0.05, ez * 0.5)),
            yaw_rate=0.0,
            timestamp=telemetry.timestamp,
        )
        return self._limiter.limit(raw, is_approach=True)


class ApproachController:
    """Controlador proporcional de aproximação visual a balões com desaceleração final."""

    def __init__(
        self,
        gains: BalloonControlConfig,
        target_distance_min_m: float = 0.0,
        target_distance_max_m: float = 0.05,
        limiter: Optional[VelocityLimiter] = None,
    ) -> None:
        self._gains = gains
        self._min_dist = float(target_distance_min_m)
        self._max_dist = float(target_distance_max_m)
        if limiter is not None:
            self._limiter = limiter
        else:
            self._limiter = VelocityLimiter(
                approach_max_vxy_mps=gains.approach_max_vxy_mps,
                approach_max_vz_mps=gains.approach_max_vxy_mps,
            )

    @property
    def limiter(self) -> VelocityLimiter:
        return self._limiter

    def reset(self) -> None:
        self._limiter.reset()

    def compute(
        self,
        telemetry: Telemetry,
        estimate: Optional[DistanceEstimate],
        *,
        dt_s: Optional[float] = None,
    ) -> VelocityCommand:
        """Calcula comando de aproximação visual; sem estimativa válida, retorna comando zero."""
        if estimate is None or not estimate.valid or estimate.distance_m is None:
            self._limiter.reset()
            return VelocityCommand.zero(telemetry.timestamp)

        d = estimate.distance_m
        desired_d = 0.5 * (self._min_dist + self._max_dist)

        if d <= self._min_dist:
            # Recuo preventivo caso ultrapasse o limite mínimo de segurança
            v_forward = -0.10
        else:
            v_forward = self._gains.kp_forward * (d - desired_d)

        v_right = self._gains.kp_lateral * estimate.center_offset_x_norm * 0.35
        vz = -self._gains.kp_vertical * estimate.center_offset_y_norm * 0.35
        yaw_rate = -self._gains.kp_yaw * estimate.center_offset_x_norm

        is_close = d <= self._gains.approach_slowdown_distance_m
        if is_close:
            max_v = self._gains.approach_max_vxy_mps
            speed = math.hypot(v_forward, v_right)
            if speed > max_v and speed > 1e-9:
                scale = max_v / speed
                v_forward *= scale
                v_right *= scale

        # Transformação corpo (frente/direita) -> referencial local (x, y)
        cos_y = math.cos(telemetry.yaw)
        sin_y = math.sin(telemetry.yaw)
        vx = v_forward * cos_y + v_right * sin_y
        vy = v_forward * sin_y - v_right * cos_y

        raw = VelocityCommand(
            vx=vx,
            vy=vy,
            vz=vz,
            yaw_rate=yaw_rate,
            timestamp=telemetry.timestamp,
        )
        return self._limiter.limit(raw, is_approach=is_close, dt_s=dt_s)

    def compute_retreat(
        self,
        telemetry: Telemetry,
        retreat_heading_rad: float,
        target_altitude_m: float,
        *,
        dt_s: Optional[float] = None,
    ) -> VelocityCommand:
        """Calcula comando de recuo controlado em sentido oposto à aproximação."""
        back_speed = min(0.25, self._gains.approach_max_vxy_mps + 0.05)
        vx = -back_speed * math.cos(retreat_heading_rad)
        vy = -back_speed * math.sin(retreat_heading_rad)
        vz = self._gains.kp_vertical * (target_altitude_m - telemetry.altitude_m)
        raw = VelocityCommand(vx=vx, vy=vy, vz=vz, yaw_rate=0.0, timestamp=telemetry.timestamp)
        return self._limiter.limit(raw, is_approach=True, dt_s=dt_s)

    def compute_return_home(
        self,
        telemetry: Telemetry,
        home: Vector3D,
        *,
        dt_s: Optional[float] = None,
    ) -> VelocityCommand:
        """Calcula comando de retorno controlado ao ponto inicial `(0, 0, z)`."""
        ex = home.x - telemetry.x
        ey = home.y - telemetry.y
        ez = home.z - telemetry.z
        dist_xy = math.hypot(ex, ey)
        raw = VelocityCommand(
            vx=0.6 * ex,
            vy=0.6 * ey,
            vz=self._gains.kp_vertical * ez,
            yaw_rate=0.0,
            timestamp=telemetry.timestamp,
        )
        return self._limiter.limit(raw, is_approach=(dist_xy <= 0.45), dt_s=dt_s)
