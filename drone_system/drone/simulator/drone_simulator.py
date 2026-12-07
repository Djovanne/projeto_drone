"""Simulador leve em Python para testes offline da arquitetura de controle.

Modela cinemática 3D com limites de velocidade e aceleração, consumo de bateria,
estados de voo, injeção de falhas e renderização pinhole de balões coloridos
para validação offline dos Projetos 1 e 2.
"""

from __future__ import annotations

from dataclasses import dataclass
import logging
import math
import threading
import time
from typing import Iterable, Optional

import cv2
import numpy as np

from core.models import CameraFrame, ConnectionState, FlightState, Telemetry, Vector3D
from drone.interface import DroneInterface

logger = logging.getLogger(__name__)

# Cores BGR alinhadas com as faixas HSV de config/project2_balloons.yaml
BALLOON_COLOR_BGR: dict[str, tuple[int, int, int]] = {
    "red": (15, 15, 230),
    "blue": (230, 50, 15),
    "green": (30, 200, 30),
    "yellow": (10, 230, 230),
}


@dataclass(frozen=True)
class SimulatedBalloon:
    """Representação de um balão estacionário no ambiente simulado."""

    name: str
    color: str
    position: Vector3D
    diameter_m: float = 0.25


class DroneSimulator(DroneInterface):
    """Implementação simulada de `DroneInterface` com cinemática e câmera sintética."""

    def __init__(
        self,
        max_vxy_mps: float = 0.45,
        max_vz_mps: float = 0.30,
        max_yaw_rate_radps: float = 0.60,
        max_accel_mps2: float = 0.50,
        frame_width: int = 640,
        frame_height: int = 360,
        focal_length_px: float = 520.0,
        camera_to_prop_offset_m: float = 0.15,
        initial_battery_pct: float = 100.0,
        realtime: bool = True,
        sim_hz: float = 50.0,
        balloons: Optional[Iterable[SimulatedBalloon]] = None,
    ) -> None:
        self._max_vxy = float(max_vxy_mps)
        self._max_vz = float(max_vz_mps)
        self._max_yaw_rate = float(max_yaw_rate_radps)
        self._max_accel = float(max_accel_mps2)
        self._frame_width = int(frame_width)
        self._frame_height = int(frame_height)
        self._focal_length_px = float(focal_length_px)
        self._camera_to_prop_offset_m = float(camera_to_prop_offset_m)
        self._realtime = bool(realtime)
        self._sim_hz = max(10.0, float(sim_hz))

        self._lock = threading.RLock()
        self._stop_event = threading.Event()
        self._sim_thread: Optional[threading.Thread] = None

        self._connected = False
        self._x = 0.0
        self._y = 0.0
        self._z = 0.0
        self._vx = 0.0
        self._vy = 0.0
        self._vz = 0.0
        self._yaw = 0.0
        self._cmd_vx = 0.0
        self._cmd_vy = 0.0
        self._cmd_vz = 0.0
        self._cmd_yaw_rate = 0.0

        self._target_altitude_m = 1.80
        self._landing_max_vz = 0.50
        self._returning_home = False
        self._battery_pct = float(initial_battery_pct)
        self._flight_state = FlightState.DISCONNECTED
        self._position_valid = True
        self._telemetry_frozen = False
        self._frozen_telemetry: Optional[Telemetry] = None
        self._sim_time_s = time.time()
        self._frame_id = 0
        self._balloons: list[SimulatedBalloon] = list(balloons) if balloons is not None else []

    # ------------------------------------------------------------------
    # Interface DroneInterface
    # ------------------------------------------------------------------

    def connect(self) -> bool:
        """Conecta ao simulador e inicia a thread de simulação se `realtime=True`."""
        with self._lock:
            if self._connected:
                return True
            self._connected = True
            self._flight_state = FlightState.IDLE
            self._sim_time_s = time.time()
            self._stop_event.clear()

        if self._realtime:
            self._sim_thread = threading.Thread(
                target=self._sim_loop,
                name="DroneSimulator-Loop",
                daemon=True,
            )
            self._sim_thread.start()

        logger.info("DroneSimulator conectado (realtime=%s).", self._realtime)
        return True

    def disconnect(self) -> None:
        """Encerra o simulador e aguarda finalização da thread interna."""
        self._stop_event.set()
        if (
            self._sim_thread is not None
            and self._sim_thread.is_alive()
            and self._sim_thread is not threading.current_thread()
        ):
            self._sim_thread.join(timeout=1.5)

        with self._lock:
            self._connected = False
            self._flight_state = FlightState.DISCONNECTED
            self._vx = self._vy = self._vz = 0.0
            self._cmd_vx = self._cmd_vy = self._cmd_vz = self._cmd_yaw_rate = 0.0

        logger.info("DroneSimulator desconectado.")

    def is_connected(self) -> bool:
        with self._lock:
            return self._connected

    def get_connection_state(self) -> ConnectionState:
        with self._lock:
            if not self._connected:
                return ConnectionState.DISCONNECTED
            if self._telemetry_frozen:
                return ConnectionState.TIMEOUT
            return ConnectionState.CONNECTED

    def is_communication_healthy(self) -> bool:
        with self._lock:
            return self._connected and not self._telemetry_frozen

    def takeoff(self, target_altitude_m: float = 1.80) -> bool:
        with self._lock:
            if not self._connected:
                return False
            self._target_altitude_m = max(0.2, float(target_altitude_m))
            self._returning_home = False
            self._cmd_vx = self._cmd_vy = self._cmd_vz = self._cmd_yaw_rate = 0.0
            self._flight_state = FlightState.TAKING_OFF
            logger.info("Simulador: decolagem iniciada até %.2f m.", self._target_altitude_m)
            return True

    def land(self, max_vz_mps: float = 0.50) -> bool:
        with self._lock:
            if not self._connected:
                return False
            self._landing_max_vz = max(0.05, float(max_vz_mps))
            self._returning_home = False
            self._cmd_vx = self._cmd_vy = self._cmd_yaw_rate = 0.0
            self._cmd_vz = -min(self._max_vz, self._landing_max_vz)
            self._flight_state = FlightState.LANDING
            logger.info(
                "Simulador: pouso suave iniciado (vz_max=%.2f m/s).",
                self._landing_max_vz,
            )
            return True

    def return_to_home(self) -> bool:
        with self._lock:
            if not self._connected:
                return False
            if self._flight_state not in (FlightState.FLYING, FlightState.HOVERING):
                return False
            self._returning_home = True
            self._flight_state = FlightState.FLYING
            logger.info("Simulador: retorno ao ponto inicial (0, 0) acionado.")
            return True

    def send_velocity_command(
        self,
        vx: float,
        vy: float,
        vz: float,
        yaw_rate: float = 0.0,
    ) -> bool:
        with self._lock:
            if not self._connected or self._telemetry_frozen:
                return False
            if self._flight_state not in (FlightState.FLYING, FlightState.HOVERING):
                return False

            # Satura comando pelos limites físicos configurados
            horiz_speed = math.hypot(vx, vy)
            if horiz_speed > self._max_vxy and horiz_speed > 1e-9:
                scale = self._max_vxy / horiz_speed
                vx *= scale
                vy *= scale
            vz = max(-self._max_vz, min(self._max_vz, float(vz)))
            yaw_rate = max(-self._max_yaw_rate, min(self._max_yaw_rate, float(yaw_rate)))

            self._returning_home = False
            self._cmd_vx = float(vx)
            self._cmd_vy = float(vy)
            self._cmd_vz = float(vz)
            self._cmd_yaw_rate = float(yaw_rate)
            self._flight_state = FlightState.FLYING
            return True

    def emergency_hover(self, reason: str = "emergency") -> bool:
        with self._lock:
            if not self._connected:
                return False
            self._returning_home = False
            self._cmd_vx = self._cmd_vy = self._cmd_vz = self._cmd_yaw_rate = 0.0
            self._vx = self._vy = self._vz = 0.0
            if self._z > 0.05:
                self._flight_state = FlightState.HOVERING
            logger.warning("Simulador: emergency_hover acionado (%s).", reason)
            return True

    def get_telemetry(self) -> Optional[Telemetry]:
        with self._lock:
            if not self._connected:
                return None
            if self._telemetry_frozen:
                return self._frozen_telemetry
            ts = time.time() if self._realtime else self._sim_time_s
            return Telemetry(
                x=self._x,
                y=self._y,
                z=self._z,
                vx=self._vx,
                vy=self._vy,
                vz=self._vz,
                roll=0.0,
                pitch=0.0,
                yaw=self._yaw,
                battery_pct=self._battery_pct,
                flight_state=self._flight_state,
                timestamp=ts,
                position_valid=self._position_valid,
            )

    def get_latest_frame(self) -> Optional[CameraFrame]:
        with self._lock:
            if not self._connected:
                return None
            frame_img = self._render_camera_frame_locked()
            self._frame_id += 1
            ts = time.time() if self._realtime else self._sim_time_s
            return CameraFrame(
                image=frame_img,
                timestamp=ts,
                width=self._frame_width,
                height=self._frame_height,
                frame_id=self._frame_id,
            )

    # ------------------------------------------------------------------
    # Passo determinístico e utilitários de cenário / injeção de falhas
    # ------------------------------------------------------------------

    def step(self, dt: float) -> None:
        """Avança a simulação cinemática em `dt` segundos (útil para testes determinísticos)."""
        if dt <= 0.0:
            return
        with self._lock:
            if not self._connected:
                return
            self._sim_time_s += dt
            self._integrate_locked(dt)

    def set_balloons(self, balloons: Iterable[SimulatedBalloon]) -> None:
        """Substitui a lista de balões presentes no ambiente simulado."""
        with self._lock:
            self._balloons = list(balloons)

    def add_balloon(self, balloon: SimulatedBalloon) -> None:
        """Adiciona um balão ao ambiente simulado."""
        with self._lock:
            self._balloons.append(balloon)

    def set_battery_pct(self, battery_pct: float) -> None:
        """Ajusta o nível de bateria simulado (para testes de falha crítica)."""
        with self._lock:
            self._battery_pct = max(0.0, min(100.0, float(battery_pct)))

    def set_position_valid(self, valid: bool) -> None:
        """Simula perda/recuperação do posicionamento visual em sala."""
        with self._lock:
            self._position_valid = bool(valid)

    def set_telemetry_frozen(self, frozen: bool) -> None:
        """Simula congelamento de telemetria (staleness / timeout)."""
        with self._lock:
            if frozen and not self._telemetry_frozen:
                self._frozen_telemetry = self.get_telemetry()
            self._telemetry_frozen = bool(frozen)

    # ------------------------------------------------------------------
    # Dinâmica interna e câmera sintética
    # ------------------------------------------------------------------

    def _sim_loop(self) -> None:
        period = 1.0 / self._sim_hz
        last = time.monotonic()
        while not self._stop_event.is_set():
            now = time.monotonic()
            dt = max(0.0, min(0.1, now - last))
            last = now
            self.step(dt)
            self._stop_event.wait(period)

    def _integrate_locked(self, dt: float) -> None:
        max_dv = self._max_accel * dt

        if self._flight_state is FlightState.TAKING_OFF:
            err_z = self._target_altitude_m - self._z
            if abs(err_z) <= 0.02 and abs(self._vz) <= 0.05:
                self._z = self._target_altitude_m
                self._vx = self._vy = self._vz = 0.0
                self._flight_state = FlightState.HOVERING
            else:
                desired_vz = max(-self._max_vz, min(self._max_vz, err_z * 1.2))
                self._vx = self._approach_value(self._vx, 0.0, max_dv)
                self._vy = self._approach_value(self._vy, 0.0, max_dv)
                self._vz = self._approach_value(self._vz, desired_vz, max_dv)
                self._z = max(0.0, self._z + self._vz * dt)

        elif self._flight_state in (FlightState.FLYING, FlightState.HOVERING):
            if self._returning_home:
                err_x = -self._x
                err_y = -self._y
                dist = math.hypot(err_x, err_y)
                if dist <= 0.05:
                    self._cmd_vx = self._cmd_vy = self._cmd_vz = self._cmd_yaw_rate = 0.0
                    self._returning_home = False
                    self._flight_state = FlightState.HOVERING
                else:
                    speed = min(self._max_vxy, dist * 0.8)
                    self._cmd_vx = speed * (err_x / dist)
                    self._cmd_vy = speed * (err_y / dist)
                    self._cmd_vz = 0.0

            self._vx = self._approach_value(self._vx, self._cmd_vx, max_dv)
            self._vy = self._approach_value(self._vy, self._cmd_vy, max_dv)
            self._vz = self._approach_value(self._vz, self._cmd_vz, max_dv)

            self._x += self._vx * dt
            self._y += self._vy * dt
            self._z = max(0.0, self._z + self._vz * dt)
            self._yaw = (self._yaw + self._cmd_yaw_rate * dt + math.pi) % (2.0 * math.pi) - math.pi

            if (
                not self._returning_home
                and abs(self._cmd_vx) < 1e-6
                and abs(self._cmd_vy) < 1e-6
                and abs(self._cmd_vz) < 1e-6
                and math.hypot(self._vx, self._vy) < 0.02
                and abs(self._vz) < 0.02
            ):
                self._flight_state = FlightState.HOVERING

        elif self._flight_state is FlightState.LANDING:
            target_vz = -min(self._max_vz, self._landing_max_vz)
            # Reduz suavemente nos últimos 30 cm para toque controlado (P04 <= 0,5 m/s)
            if self._z < 0.30:
                target_vz = -min(abs(target_vz), max(0.12, self._z * 0.8))
            self._vx = self._approach_value(self._vx, 0.0, max_dv)
            self._vy = self._approach_value(self._vy, 0.0, max_dv)
            self._vz = self._approach_value(self._vz, target_vz, max_dv)
            self._x += self._vx * dt
            self._y += self._vy * dt
            self._z = max(0.0, self._z + self._vz * dt)
            if self._z <= 0.005:
                self._z = 0.0
                self._vx = self._vy = self._vz = 0.0
                self._flight_state = FlightState.LANDED

        # Consumo realista (~1% a cada 12 s em voo -> ~1200 s autonomia teórica)
        if self._flight_state in (
            FlightState.TAKING_OFF,
            FlightState.FLYING,
            FlightState.HOVERING,
            FlightState.LANDING,
        ):
            self._battery_pct = max(0.0, self._battery_pct - (dt / 12.0))

    @staticmethod
    def _approach_value(current: float, target: float, max_delta: float) -> float:
        delta = target - current
        if abs(delta) <= max_delta:
            return target
        return current + math.copysign(max_delta, delta)

    def _render_camera_frame_locked(self) -> np.ndarray:
        """Renderiza cena pinhole BGR projetando balões virtuais à frente do drone."""
        frame = np.full((self._frame_height, self._frame_width, 3), 235, dtype=np.uint8)
        horizon_y = int(self._frame_height * 0.65)
        frame[horizon_y:, :] = (205, 205, 205)

        cos_y = math.cos(self._yaw)
        sin_y = math.sin(self._yaw)
        cx_img = self._frame_width / 2.0
        cy_img = self._frame_height / 2.0

        projected: list[tuple[float, int, int, int, tuple[int, int, int]]] = []
        for balloon in self._balloons:
            dx = balloon.position.x - self._x
            dy = balloon.position.y - self._y
            dz = balloon.position.z - self._z

            # Coordenadas no referencial da câmera (frente = +forward, direita = +right, cima = +dz)
            forward = dx * cos_y + dy * sin_y
            right = dx * sin_y - dy * cos_y
            if forward <= 0.08:
                continue

            u = int(round(cx_img + self._focal_length_px * (right / forward)))
            v = int(round(cy_img - self._focal_length_px * (dz / forward)))
            radius_px = int(round(self._focal_length_px * (balloon.diameter_m / 2.0) / forward))
            if radius_px < 2:
                continue

            # Descarta se completamente fora do quadro
            if (
                u + radius_px < 0
                or u - radius_px >= self._frame_width
                or v + radius_px < 0
                or v - radius_px >= self._frame_height
            ):
                continue

            bgr = BALLOON_COLOR_BGR.get(balloon.color.lower(), (180, 50, 180))
            projected.append((forward, u, v, radius_px, bgr))

        # Algoritmo do pintor: desenha do mais distante para o mais próximo
        projected.sort(key=lambda item: item[0], reverse=True)
        for _, u, v, radius_px, bgr in projected:
            cv2.circle(frame, (u, v), radius_px, bgr, -1)

        return frame
