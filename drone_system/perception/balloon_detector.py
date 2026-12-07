"""Detecção e classificação de balões por cor em HSV com OpenCV (Requisito R02).

Completamente desacoplado da máquina de estados: recebe um `CameraFrame`,
aplica limiarização em HSV (suportando múltiplos intervalos por cor, como o
vermelho no OpenCV), operações morfológicas, contornos e círculo mínimo,
retornando objetos `BalloonDetection` estruturados.
"""

from __future__ import annotations

import math
from typing import Optional

import cv2
import numpy as np

from core.models import (
    BalloonDetection,
    BalloonMissionConfig,
    CameraFrame,
    HSVRange,
    PerceptionResult,
)


class BalloonDetector:
    """Detector de balões por cor em espaço HSV com suporte a cores-alvo e não-alvo."""

    def __init__(self, config: BalloonMissionConfig) -> None:
        self._config = config
        self._target_colors = frozenset(c.lower() for c in config.target_colors)
        self._kernel = cv2.getStructuringElement(
            cv2.MORPH_ELLIPSE,
            (config.perception.morph_kernel_size, config.perception.morph_kernel_size),
        )

    def detect(self, frame: CameraFrame) -> tuple[BalloonDetection, ...]:
        """Detecta e classifica todos os balões visíveis no `frame` BGR."""
        image = frame.image
        if image is None or not isinstance(image, np.ndarray) or image.size == 0:
            return ()

        height, width = image.shape[:2]
        hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
        margin = self._config.perception.border_margin_px
        detections: list[BalloonDetection] = []

        for color_name, hsv_ranges in self._config.color_hsv_ranges.items():
            mask = self._build_color_mask(hsv, hsv_ranges)
            contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            is_target = color_name.lower() in self._target_colors

            for contour in contours:
                area = float(cv2.contourArea(contour))
                if area < self._config.perception.min_contour_area_px:
                    continue

                (cx, cy), radius = cv2.minEnclosingCircle(contour)
                if radius < self._config.perception.min_radius_px:
                    continue

                x, y, w, h = cv2.boundingRect(contour)
                touches_border = (
                    x <= margin
                    or y <= margin
                    or (x + w) >= (width - margin)
                    or (y + h) >= (height - margin)
                )

                circle_area = math.pi * (radius ** 2)
                circularity = min(1.0, area / circle_area) if circle_area > 1e-6 else 0.0

                detections.append(
                    BalloonDetection(
                        color=color_name.lower(),
                        is_target=is_target,
                        center_x_px=float(cx),
                        center_y_px=float(cy),
                        radius_px=float(radius),
                        area_px=area,
                        touches_border=touches_border,
                        confidence=float(circularity),
                        timestamp=frame.timestamp,
                    )
                )

        # Prioriza cores-alvo e, em seguida, maior raio aparente (alvo mais próximo)
        detections.sort(key=lambda d: (not d.is_target, -d.radius_px, -d.area_px))
        return tuple(detections)

    def select_primary_target(
        self,
        detections: tuple[BalloonDetection, ...],
    ) -> Optional[BalloonDetection]:
        """Seleciona o principal balão de cor-alvo (maior raio aparente)."""
        for det in detections:
            if det.is_target:
                return det
        return None

    def compute_color_area_ratio(self, frame: CameraFrame, color: str) -> float:
        """Calcula a fração de pixels ocupados por `color` no frame (usado no fallback próximo)."""
        image = frame.image
        if image is None or not isinstance(image, np.ndarray) or image.size == 0:
            return 0.0
        hsv_ranges = self._config.color_hsv_ranges.get(color.lower())
        if not hsv_ranges:
            return 0.0

        hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
        mask = self._build_color_mask(hsv, hsv_ranges)
        total_pixels = float(mask.shape[0] * mask.shape[1])
        if total_pixels <= 0.0:
            return 0.0
        return float(cv2.countNonZero(mask)) / total_pixels

    def _build_color_mask(
        self,
        hsv_image: np.ndarray,
        ranges: tuple[HSVRange, ...],
    ) -> np.ndarray:
        combined: Optional[np.ndarray] = None
        for hsv_range in ranges:
            lower = np.array(hsv_range.lower, dtype=np.uint8)
            upper = np.array(hsv_range.upper, dtype=np.uint8)
            part = cv2.inRange(hsv_image, lower, upper)
            combined = part if combined is None else cv2.bitwise_or(combined, part)

        assert combined is not None
        cleaned = cv2.morphologyEx(combined, cv2.MORPH_OPEN, self._kernel)
        cleaned = cv2.morphologyEx(cleaned, cv2.MORPH_CLOSE, self._kernel)
        return cleaned


def draw_detections_overlay(
    frame_bgr: np.ndarray,
    perception: Optional[PerceptionResult] = None,
) -> np.ndarray:
    """Desenha círculo, bounding box e distância estimada sobre uma cópia do frame BGR."""
    canvas = frame_bgr.copy()
    h, w = canvas.shape[:2]

    # Mira central sutil da câmera
    cx_img, cy_img = w // 2, h // 2
    cv2.line(canvas, (cx_img - 12, cy_img), (cx_img + 12, cy_img), (180, 180, 180), 1)
    cv2.line(canvas, (cx_img, cy_img - 12), (cx_img, cy_img + 12), (180, 180, 180), 1)

    if perception is None or not perception.detections:
        return canvas

    selected = perception.selected_target
    est = perception.distance_estimate

    for det in perception.detections:
        is_selected = selected is not None and det == selected
        cx = int(round(det.center_x_px))
        cy = int(round(det.center_y_px))
        r = max(2, int(round(det.radius_px)))

        if is_selected:
            box_color = (0, 220, 0)  # Verde vivo para o alvo selecionado
            thickness = 2
        elif det.is_target:
            box_color = (0, 200, 255)  # Amarelo para outros alvos potenciais
            thickness = 2
        else:
            box_color = (160, 160, 160)  # Cinza para cores não-alvo ignoradas
            thickness = 1

        # Círculo mínimo + bounding box
        cv2.circle(canvas, (cx, cy), r, box_color, thickness)
        cv2.circle(canvas, (cx, cy), 3, box_color, -1)
        x1 = max(0, cx - r)
        y1 = max(0, cy - r)
        x2 = min(w - 1, cx + r)
        y2 = min(h - 1, cy + r)
        cv2.rectangle(canvas, (x1, y1), (x2, y2), box_color, 1)

        tag = "ALVO" if det.is_target else "IGNORAR"
        label = f"{det.color.upper()} [{tag}]"
        if is_selected and est is not None and est.valid and est.distance_m is not None:
            unc_txt = f" +/-{est.uncertainty_m:.3f}" if est.uncertainty_m is not None else ""
            mode_txt = " [FB]" if est.method.value == "border_fallback" else ""
            label = f"{label} d={est.distance_m:.3f}{unc_txt}m{mode_txt}"

        text_y = max(18, y1 - 8)
        cv2.putText(
            canvas,
            label,
            (max(4, x1), text_y),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.48,
            box_color,
            1,
            cv2.LINE_AA,
        )

    return canvas
