"""Fábrica de backends (`simulation` ou `dji_android`) controlada via configuração YAML."""

from __future__ import annotations

from typing import Callable, Iterable, Optional

from core.models import (
    BackendType,
    BalloonMissionConfig,
    MissionConfig,
    SystemConfig,
)
from drone.android_bridge.android_bridge_adapter import AndroidBridgeAdapter
from drone.interface import DroneInterface
from drone.simulator.drone_simulator import DroneSimulator, SimulatedBalloon


def create_drone(
    system_config: SystemConfig,
    mission_config: Optional[MissionConfig] = None,
    *,
    realtime_sim: bool = True,
    simulated_balloons: Optional[Iterable[SimulatedBalloon]] = None,
    on_watchdog_timeout: Optional[Callable[[str], None]] = None,
    announce_console: bool = True,
) -> DroneInterface:
    """Instancia `DroneSimulator` ou `AndroidBridgeAdapter` conforme `system.yaml`."""
    if system_config.backend is BackendType.SIMULATION:
        focal_length_px = 520.0
        camera_to_prop_offset_m = 0.15
        if isinstance(mission_config, BalloonMissionConfig):
            focal_length_px = mission_config.estimation.focal_length_px
            camera_to_prop_offset_m = mission_config.estimation.camera_to_prop_offset_m

        return DroneSimulator(
            max_vxy_mps=system_config.safety.max_vxy_mps,
            max_vz_mps=system_config.safety.max_vz_mps,
            max_yaw_rate_radps=system_config.safety.max_yaw_rate_radps,
            max_accel_mps2=system_config.safety.max_accel_mps2,
            frame_width=system_config.network.frame_width,
            frame_height=system_config.network.frame_height,
            focal_length_px=focal_length_px,
            camera_to_prop_offset_m=camera_to_prop_offset_m,
            realtime=realtime_sim,
            balloons=simulated_balloons,
        )

    if system_config.backend is BackendType.DJI_ANDROID:
        return AndroidBridgeAdapter(
            network_config=system_config.network,
            on_watchdog_timeout=on_watchdog_timeout,
            announce_console=announce_console,
        )

    raise ValueError(f"Backend não suportado: {system_config.backend}")
