"""Testes de percepção OpenCV (HSV), estimação híbrida de distância e overlay (Etapa 5)."""

from __future__ import annotations

from pathlib import Path

import cv2
import numpy as np
import pytest

from core.config_loader import ConfigLoader
from core.models import (
    BalloonDetection,
    BalloonMissionConfig,
    CameraFrame,
    DistanceEstimateMethod,
    FlightState,
    Telemetry,
    Vector3D,
)
from drone.simulator.drone_simulator import BALLOON_COLOR_BGR, DroneSimulator, SimulatedBalloon
from perception.balloon_detector import BalloonDetector, draw_detections_overlay
from perception.distance_estimator import BalloonPerceptionPipeline, DistanceEstimator

PROJECT_ROOT = Path(__file__).resolve().parent.parent


def _load_p2_config() -> BalloonMissionConfig:
    cfg = ConfigLoader.load_mission_config(PROJECT_ROOT / "config" / "project2_balloons.yaml")
    assert isinstance(cfg, BalloonMissionConfig)
    return cfg


def _make_blank_frame(width: int = 640, height: int = 360) -> np.ndarray:
    return np.full((height, width, 3), 235, dtype=np.uint8)


def test_balloon_detector_classifies_target_and_non_target_colors() -> None:
    cfg = _load_p2_config()
    detector = BalloonDetector(cfg)

    img = _make_blank_frame()
    # Balão vermelho (alvo), azul (alvo), verde (não-alvo) e amarelo (não-alvo)
    cv2.circle(img, (150, 180), 32, BALLOON_COLOR_BGR["red"], -1)
    cv2.circle(img, (320, 180), 24, BALLOON_COLOR_BGR["blue"], -1)
    cv2.circle(img, (470, 180), 28, BALLOON_COLOR_BGR["green"], -1)
    cv2.circle(img, (580, 180), 22, BALLOON_COLOR_BGR["yellow"], -1)

    frame = CameraFrame(image=img, timestamp=10.0, width=640, height=360, frame_id=1)
    detections = detector.detect(frame)

    by_color = {d.color: d for d in detections}
    assert set(by_color.keys()) == {"red", "blue", "green", "yellow"}
    assert by_color["red"].is_target is True
    assert by_color["blue"].is_target is True
    assert by_color["green"].is_target is False
    assert by_color["yellow"].is_target is False

    # O alvo principal deve ser o vermelho (maior raio aparente entre cores-alvo)
    primary = detector.select_primary_target(detections)
    assert primary is not None
    assert primary.color == "red"
    assert primary.radius_px == pytest.approx(32.0, abs=2.5)
    assert primary.touches_border is False

    # Quadro vazio retorna tupla vazia sem erros
    empty_frame = CameraFrame(
        image=_make_blank_frame(), timestamp=10.1, width=640, height=360, frame_id=2
    )
    assert detector.detect(empty_frame) == ()


def test_distance_estimator_discounts_radius_and_camera_prop_offset() -> None:
    cfg = _load_p2_config()
    estimator = DistanceEstimator(cfg)

    # f=520 px, D=0.25 m, camera_to_prop_offset=0.15 m
    # Para Z_centro = 1.00 m -> r = f * D / (2 * 1.0) = 65.0 px
    # Distância esperada superfície -> envelope = 1.00 - 0.125 - 0.15 = 0.725 m
    det = BalloonDetection(
        color="red",
        is_target=True,
        center_x_px=320.0,
        center_y_px=180.0,
        radius_px=65.0,
        area_px=3.14159 * 65.0 * 65.0,
        touches_border=False,
        timestamp=10.0,
    )
    est = estimator.estimate(det, frame_width=640, frame_height=360)

    assert est.valid is True
    assert est.method is DistanceEstimateMethod.APPARENT_SIZE
    assert est.distance_m == pytest.approx(0.725, abs=1e-4)
    assert est.uncertainty_m is not None and est.uncertainty_m > 0.0
    assert est.center_offset_x_norm == pytest.approx(0.0)
    assert est.center_offset_y_norm == pytest.approx(0.0)

    # Sem detecção -> estimativa marcada como inválida
    invalid = estimator.estimate(None, frame_width=640, frame_height=360)
    assert invalid.valid is False
    assert invalid.method is DistanceEstimateMethod.INVALID
    assert invalid.distance_m is None


def test_distance_estimator_border_fallback_near_5cm() -> None:
    cfg = _load_p2_config()
    pipeline = BalloonPerceptionPipeline(cfg)

    # Balão vermelho muito próximo enchendo > 45% do quadro e encostando nas bordas
    img = _make_blank_frame(640, 360)
    cv2.circle(img, (320, 180), 215, BALLOON_COLOR_BGR["red"], -1)

    frame = CameraFrame(image=img, timestamp=20.0, width=640, height=360, frame_id=5)
    tel = Telemetry(
        x=0.7,
        y=0.0,
        z=1.8,
        vx=0.0,
        vy=0.0,
        vz=0.0,
        roll=0.0,
        pitch=0.0,
        yaw=0.0,
        battery_pct=95.0,
        flight_state=FlightState.HOVERING,
        timestamp=20.0,
    )

    result = pipeline(frame, tel)
    assert result.has_target is True
    assert result.selected_target is not None
    assert result.selected_target.touches_border is True
    assert result.distance_estimate is not None
    assert result.distance_estimate.valid is True
    assert result.distance_estimate.method is DistanceEstimateMethod.BORDER_FALLBACK
    assert result.distance_estimate.distance_m is not None
    assert 0.0 < result.distance_estimate.distance_m <= 0.05

    # Overlay desenha sem alterar a imagem original
    original_copy = img.copy()
    annotated = draw_detections_overlay(img, result)
    assert np.array_equal(img, original_copy)
    assert not np.array_equal(annotated, img)


def test_perception_pipeline_matches_drone_simulator_ground_truth() -> None:
    cfg = _load_p2_config()
    pipeline = BalloonPerceptionPipeline(cfg)

    # Balão vermelho real a 1.00 m à frente do drone em (0, 0, 1.80)
    # Distância de referência da superfície ao envelope = 1.00 - 0.125 - 0.15 = 0.725 m
    balloon = SimulatedBalloon(
        name="red_gt",
        color="red",
        position=Vector3D(1.0, 0.0, 1.80),
        diameter_m=0.25,
    )
    sim = DroneSimulator(
        frame_width=640,
        frame_height=360,
        focal_length_px=cfg.estimation.focal_length_px,
        camera_to_prop_offset_m=cfg.estimation.camera_to_prop_offset_m,
        realtime=False,
        balloons=[balloon],
    )
    sim.connect()
    sim.takeoff(1.80)
    for _ in range(120):
        sim.step(0.1)

    tel = sim.get_telemetry()
    frame = sim.get_latest_frame()
    assert tel is not None and frame is not None

    result = pipeline(frame, tel)
    sim.disconnect()

    assert result.has_target is True
    assert result.selected_target is not None
    assert result.selected_target.color == "red"
    assert result.distance_estimate is not None
    assert result.distance_estimate.valid is True
    assert result.distance_estimate.distance_m == pytest.approx(0.725, abs=0.03)
