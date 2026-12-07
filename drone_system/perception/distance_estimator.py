"""Estimação híbrida de distância até balões e incerteza (Requisitos R04 e R05).

Modo principal (`APPARENT_SIZE`):
- Estima a distância até o centro do balão pelo tamanho aparente:
    Z_centro = (f * D) / (2 * r)
- Desconta o raio do balão (D / 2) e o offset físico da câmera até a ponta
  frontal das hélices (`camera_to_prop_offset_m`), obtendo a distância `d`
  entre a superfície do balão e o envelope externo do drone (R04).
- Propaga a incerteza a partir do erro no diâmetro e do erro no raio em pixels (R05).
- Suaviza via média móvel configurável (`moving_average_window`).

Modo fallback próximo (`BORDER_FALLBACK`, risco técnico da Seção 8):
- Quando o balão encosta nas bordas do frame perto de 5 cm (`touches_border=True`),
  o círculo mínimo subestima o raio real. Utiliza então a fração de área ocupada
  pela cor-alvo no frame (`close_range_area_ratio`) para manter estimativa estável
  na faixa `0 < d <= 0,05 m` com incerteza conservadora explícita.
"""

from __future__ import annotations

from collections import deque
import math
from typing import Optional

from core.models import (
    BalloonDetection,
    BalloonMissionConfig,
    CameraFrame,
    DistanceEstimate,
    DistanceEstimateMethod,
    PerceptionResult,
    Telemetry,
)
from perception.balloon_detector import BalloonDetector


class DistanceEstimator:
    """Estimador híbrido de distância aparente + fallback por fração de área na borda."""

    def __init__(self, config: BalloonMissionConfig) -> None:
        self._config = config
        self._window: deque[float] = deque(maxlen=config.estimation.moving_average_window)
        self._last_valid_distance_m: Optional[float] = None

    def reset(self) -> None:
        """Limpa o histórico da média móvel (ex.: ao perder o alvo ou trocar de balão)."""
        self._window.clear()
        self._last_valid_distance_m = None

    def estimate(
        self,
        detection: Optional[BalloonDetection],
        frame_width: int,
        frame_height: int,
        *,
        color_area_ratio: Optional[float] = None,
        timestamp: Optional[float] = None,
    ) -> DistanceEstimate:
        """Calcula a distância da superfície do balão até o envelope frontal do drone."""
        ts = (
            timestamp
            if timestamp is not None
            else (detection.timestamp if detection is not None else 0.0)
        )
        if detection is None or detection.radius_px <= 0.0 or frame_width <= 0 or frame_height <= 0:
            self.reset()
            return DistanceEstimate(
                distance_m=None,
                uncertainty_m=None,
                valid=False,
                method=DistanceEstimateMethod.INVALID,
                timestamp=ts,
            )

        est_cfg = self._config.estimation
        perc_cfg = self._config.perception

        offset_x_norm = max(
            -1.0,
            min(1.0, (detection.center_x_px - frame_width / 2.0) / (frame_width / 2.0)),
        )
        offset_y_norm = max(
            -1.0,
            min(1.0, (detection.center_y_px - frame_height / 2.0) / (frame_height / 2.0)),
        )

        # Cálculo base pelo tamanho aparente: Z_centro = f * D / (2 * r)
        z_center_m = (est_cfg.focal_length_px * est_cfg.balloon_diameter_m) / (
            2.0 * detection.radius_px
        )
        balloon_radius_m = est_cfg.balloon_diameter_m / 2.0
        raw_surface_dist_m = z_center_m - balloon_radius_m - est_cfg.camera_to_prop_offset_m

        # Propagação de incerteza (R05): erro no diâmetro e erro no raio em pixels
        rel_d = est_cfg.balloon_diameter_uncertainty_m / est_cfg.balloon_diameter_m
        rel_r = est_cfg.radius_uncertainty_px / detection.radius_px
        sigma_z = z_center_m * math.hypot(rel_d, rel_r)
        sigma_surface = math.hypot(sigma_z, est_cfg.balloon_diameter_uncertainty_m / 2.0)

        frame_area = float(frame_width * frame_height)
        effective_ratio = (
            float(color_area_ratio)
            if color_area_ratio is not None
            else min(1.0, detection.area_px / frame_area)
        )

        # Fallback híbrido quando o balão toca as bordas do frame perto do contato (Seção 8)
        if detection.touches_border and effective_ratio >= perc_cfg.close_range_area_ratio:
            method = DistanceEstimateMethod.BORDER_FALLBACK
            # Mapeia fração de área [close_range_area_ratio .. 0.90] para [0.048 .. 0.012 m]
            span = max(0.05, 0.90 - perc_cfg.close_range_area_ratio)
            norm_fill = max(
                0.0,
                min(1.0, (effective_ratio - perc_cfg.close_range_area_ratio) / span),
            )
            fallback_dist_m = 0.048 - norm_fill * 0.036
            # Se o tamanho aparente ainda indicar distância ligeiramente menor e positiva, usa o menor
            if 0.005 < raw_surface_dist_m < fallback_dist_m:
                raw_dist_m = raw_surface_dist_m
            else:
                raw_dist_m = fallback_dist_m
            uncertainty_m = max(0.015, sigma_surface)
        elif detection.touches_border and raw_surface_dist_m <= 0.12:
            # Transição suave quando toca borda mas ainda abaixo do limiar cheio de área
            method = DistanceEstimateMethod.BORDER_FALLBACK
            ratio_factor = max(0.0, min(1.0, effective_ratio / perc_cfg.close_range_area_ratio))
            blended = (1.0 - 0.5 * ratio_factor) * max(0.01, raw_surface_dist_m) + (
                0.5 * ratio_factor * 0.045
            )
            raw_dist_m = blended
            uncertainty_m = max(0.015, sigma_surface)
        else:
            method = DistanceEstimateMethod.APPARENT_SIZE
            raw_dist_m = raw_surface_dist_m
            uncertainty_m = sigma_surface

        self._window.append(raw_dist_m)
        smoothed_dist_m = sum(self._window) / len(self._window)
        self._last_valid_distance_m = smoothed_dist_m

        return DistanceEstimate(
            distance_m=float(smoothed_dist_m),
            uncertainty_m=float(uncertainty_m),
            valid=True,
            method=method,
            center_offset_x_norm=float(offset_x_norm),
            center_offset_y_norm=float(offset_y_norm),
            timestamp=ts,
        )


class BalloonPerceptionPipeline:
    """Combina `BalloonDetector` e `DistanceEstimator` no contrato de `MissionManager`."""

    def __init__(self, config: BalloonMissionConfig) -> None:
        self._detector = BalloonDetector(config)
        self._estimator = DistanceEstimator(config)

    @property
    def detector(self) -> BalloonDetector:
        return self._detector

    @property
    def estimator(self) -> DistanceEstimator:
        return self._estimator

    def reset(self) -> None:
        self._estimator.reset()

    def __call__(self, frame: CameraFrame, telemetry: Telemetry) -> PerceptionResult:
        _ = telemetry
        detections = self._detector.detect(frame)
        selected = self._detector.select_primary_target(detections)

        distance_estimate: Optional[DistanceEstimate] = None
        if selected is not None:
            area_ratio = (
                self._detector.compute_color_area_ratio(frame, selected.color)
                if selected.touches_border
                else None
            )
            distance_estimate = self._estimator.estimate(
                selected,
                frame_width=frame.width,
                frame_height=frame.height,
                color_area_ratio=area_ratio,
                timestamp=frame.timestamp,
            )
        else:
            self._estimator.reset()

        return PerceptionResult(
            timestamp=frame.timestamp,
            detections=detections,
            selected_target=selected,
            distance_estimate=distance_estimate,
            frame_width=frame.width,
            frame_height=frame.height,
            valid=True,
        )
