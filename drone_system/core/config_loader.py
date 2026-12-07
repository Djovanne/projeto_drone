"""Carregamento e validação rígida de arquivos de configuração YAML (R01).

Configurações inválidas levantam `ConfigValidationError`, impedindo a decolagem
e a inicialização da missão conforme especificado em docs/requisitos_missoes.pdf.
"""

from __future__ import annotations

import logging
from pathlib import Path
from typing import Any, Mapping, Sequence, Union

import yaml

from core.models import (
    AppConfig,
    BackendType,
    BalloonControlConfig,
    BalloonEstimationConfig,
    BalloonMissionConfig,
    BalloonPerceptionConfig,
    BalloonSearchParamsConfig,
    HSVRange,
    LoggingConfig,
    MissionConfig,
    MissionType,
    NetworkConfig,
    SafetyConfig,
    SafeVolumeConfig,
    SquareControlConfig,
    SquareMissionConfig,
    SystemConfig,
    Vector3D,
    Waypoint,
)

logger = logging.getLogger(__name__)

VALID_LOG_LEVELS = frozenset({"DEBUG", "INFO", "WARNING", "ERROR", "CRITICAL"})


class ConfigValidationError(ValueError):
    """Erro levantado quando um arquivo YAML está ausente, malformado ou fora das faixas."""


class ConfigLoader:
    """Responsável por carregar, validar e converter arquivos YAML em dataclasses tipadas."""

    @classmethod
    def load_app_config(
        cls,
        system_config_path: Union[str, Path],
        mission_config_path: Union[str, Path],
    ) -> AppConfig:
        """Carrega e valida em conjunto `system.yaml` e o YAML da missão selecionada."""
        sys_path = Path(system_config_path)
        mis_path = Path(mission_config_path)

        system_cfg = cls.load_system_config(sys_path)
        mission_cfg = cls.load_mission_config(mis_path)
        cls._validate_cross_constraints(system_cfg, mission_cfg)

        logger.info(
            "Configuração carregada com sucesso: backend=%s, missão=%s (%s)",
            system_cfg.backend.value,
            mission_cfg.mission_type.value,
            mission_cfg.name,
        )
        return AppConfig(
            system=system_cfg,
            mission=mission_cfg,
            system_config_path=str(sys_path),
            mission_config_path=str(mis_path),
        )

    @classmethod
    def load_system_config(cls, path: Union[str, Path]) -> SystemConfig:
        """Carrega e valida `config/system.yaml`."""
        data = cls._read_yaml_mapping(Path(path), label="sistema")

        backend_raw = cls._require_str(data, "backend", "system")
        try:
            backend = BackendType(backend_raw)
        except ValueError as exc:
            valid = ", ".join(b.value for b in BackendType)
            raise ConfigValidationError(
                f"system.backend inválido ('{backend_raw}'). Valores permitidos: {valid}."
            ) from exc

        loop_hz = cls._require_number(data, "loop_hz", "system", min_val=1.0, max_val=100.0)

        network_data = cls._require_mapping(data, "network", "system")
        network = cls._parse_network_config(network_data)

        safety_data = cls._require_mapping(data, "safety", "system")
        safety = cls._parse_safety_config(safety_data)

        logging_data = cls._require_mapping(data, "logging", "system")
        logging_cfg = cls._parse_logging_config(logging_data)

        return SystemConfig(
            backend=backend,
            loop_hz=loop_hz,
            network=network,
            safety=safety,
            logging=logging_cfg,
        )

    @classmethod
    def load_mission_config(cls, path: Union[str, Path]) -> MissionConfig:
        """Carrega e valida um YAML de missão (`square_flight` ou `balloon_search`)."""
        data = cls._read_yaml_mapping(Path(path), label="missão")

        mission_type_raw = cls._require_str(data, "mission_type", "mission")
        try:
            mission_type = MissionType(mission_type_raw)
        except ValueError as exc:
            valid = ", ".join(m.value for m in MissionType)
            raise ConfigValidationError(
                f"mission.mission_type inválido ('{mission_type_raw}'). "
                f"Valores permitidos: {valid}."
            ) from exc

        if mission_type is MissionType.SQUARE_FLIGHT:
            return cls._parse_square_mission(data)
        return cls._parse_balloon_mission(data)

    # ------------------------------------------------------------------
    # Parsers de seções do sistema
    # ------------------------------------------------------------------

    @classmethod
    def _parse_network_config(cls, data: Mapping[str, Any]) -> NetworkConfig:
        ctx = "system.network"
        host = cls._require_str(data, "host", ctx)
        port = cls._require_int(data, "port", ctx, min_val=1, max_val=65535)
        watchdog_timeout_s = cls._require_number(
            data, "watchdog_timeout_s", ctx, min_val=0.05, max_val=30.0
        )
        connect_timeout_s = cls._require_number(
            data, "connect_timeout_s", ctx, min_val=0.1, max_val=120.0
        )
        heartbeat_interval_s = cls._require_number(
            data, "heartbeat_interval_s", ctx, min_val=0.02, max_val=10.0
        )
        if heartbeat_interval_s >= watchdog_timeout_s:
            raise ConfigValidationError(
                f"{ctx}.heartbeat_interval_s ({heartbeat_interval_s}) deve ser menor que "
                f"{ctx}.watchdog_timeout_s ({watchdog_timeout_s})."
            )
        frame_width = cls._require_int(data, "frame_width", ctx, min_val=64, max_val=4096)
        frame_height = cls._require_int(data, "frame_height", ctx, min_val=64, max_val=4096)

        return NetworkConfig(
            host=host,
            port=port,
            watchdog_timeout_s=watchdog_timeout_s,
            connect_timeout_s=connect_timeout_s,
            heartbeat_interval_s=heartbeat_interval_s,
            frame_width=frame_width,
            frame_height=frame_height,
        )

    @classmethod
    def _parse_safety_config(cls, data: Mapping[str, Any]) -> SafetyConfig:
        ctx = "system.safety"
        vol_data = cls._require_mapping(data, "safe_volume", ctx)
        vol_ctx = f"{ctx}.safe_volume"

        x_min_m = cls._require_number(vol_data, "x_min_m", vol_ctx)
        x_max_m = cls._require_number(vol_data, "x_max_m", vol_ctx)
        y_min_m = cls._require_number(vol_data, "y_min_m", vol_ctx)
        y_max_m = cls._require_number(vol_data, "y_max_m", vol_ctx)
        z_min_m = cls._require_number(vol_data, "z_min_m", vol_ctx, min_val=0.0)
        z_max_m = cls._require_number(vol_data, "z_max_m", vol_ctx, min_val=0.5)
        obstacle_margin_m = cls._require_number(
            vol_data, "obstacle_margin_m", vol_ctx, min_val=0.0
        )

        if x_min_m >= x_max_m:
            raise ConfigValidationError(f"{vol_ctx}: x_min_m deve ser menor que x_max_m.")
        if y_min_m >= y_max_m:
            raise ConfigValidationError(f"{vol_ctx}: y_min_m deve ser menor que y_max_m.")
        if z_min_m >= z_max_m:
            raise ConfigValidationError(f"{vol_ctx}: z_min_m deve ser menor que z_max_m.")
        if (x_max_m - x_min_m) <= 2.0 * obstacle_margin_m:
            raise ConfigValidationError(
                f"{vol_ctx}: largura em x ({x_max_m - x_min_m:.2f} m) insuficiente para "
                f"obstacle_margin_m ({obstacle_margin_m:.2f} m)."
            )
        if (y_max_m - y_min_m) <= 2.0 * obstacle_margin_m:
            raise ConfigValidationError(
                f"{vol_ctx}: largura em y ({y_max_m - y_min_m:.2f} m) insuficiente para "
                f"obstacle_margin_m ({obstacle_margin_m:.2f} m)."
            )

        safe_volume = SafeVolumeConfig(
            x_min_m=x_min_m,
            x_max_m=x_max_m,
            y_min_m=y_min_m,
            y_max_m=y_max_m,
            z_min_m=z_min_m,
            z_max_m=z_max_m,
            obstacle_margin_m=obstacle_margin_m,
        )

        min_battery_pct = cls._require_number(
            data, "min_battery_pct", ctx, min_val=5.0, max_val=95.0
        )
        warning_battery_pct = cls._require_number(
            data, "warning_battery_pct", ctx, min_val=5.0, max_val=100.0
        )
        if warning_battery_pct <= min_battery_pct:
            raise ConfigValidationError(
                f"{ctx}.warning_battery_pct ({warning_battery_pct}) deve ser maior que "
                f"{ctx}.min_battery_pct ({min_battery_pct})."
            )

        max_mission_time_s = cls._require_number(
            data, "max_mission_time_s", ctx, min_val=10.0, max_val=3600.0
        )
        telemetry_timeout_s = cls._require_number(
            data, "telemetry_timeout_s", ctx, min_val=0.05, max_val=30.0
        )
        max_vxy_mps = cls._require_number(data, "max_vxy_mps", ctx, min_val=0.05, max_val=5.0)
        max_vz_mps = cls._require_number(data, "max_vz_mps", ctx, min_val=0.05, max_val=3.0)
        approach_max_vxy_mps = cls._require_number(
            data, "approach_max_vxy_mps", ctx, min_val=0.02, max_val=max_vxy_mps
        )
        approach_max_vz_mps = cls._require_number(
            data, "approach_max_vz_mps", ctx, min_val=0.02, max_val=max_vz_mps
        )
        max_yaw_rate_radps = cls._require_number(
            data, "max_yaw_rate_radps", ctx, min_val=0.05, max_val=3.1416
        )
        max_accel_mps2 = cls._require_number(
            data, "max_accel_mps2", ctx, min_val=0.05, max_val=5.0
        )
        wait_recovery_timeout_s = cls._require_number(
            data, "wait_recovery_timeout_s", ctx, min_val=0.5, max_val=120.0
        )
        soft_landing_max_vz_mps = cls._require_number(
            data, "soft_landing_max_vz_mps", ctx, min_val=0.05, max_val=1.0
        )
        auto_land_on_critical_failure = cls._require_bool(
            data, "auto_land_on_critical_failure", ctx
        )

        return SafetyConfig(
            safe_volume=safe_volume,
            min_battery_pct=min_battery_pct,
            warning_battery_pct=warning_battery_pct,
            max_mission_time_s=max_mission_time_s,
            telemetry_timeout_s=telemetry_timeout_s,
            max_vxy_mps=max_vxy_mps,
            max_vz_mps=max_vz_mps,
            approach_max_vxy_mps=approach_max_vxy_mps,
            approach_max_vz_mps=approach_max_vz_mps,
            max_yaw_rate_radps=max_yaw_rate_radps,
            max_accel_mps2=max_accel_mps2,
            wait_recovery_timeout_s=wait_recovery_timeout_s,
            soft_landing_max_vz_mps=soft_landing_max_vz_mps,
            auto_land_on_critical_failure=auto_land_on_critical_failure,
        )

    @classmethod
    def _parse_logging_config(cls, data: Mapping[str, Any]) -> LoggingConfig:
        ctx = "system.logging"
        output_dir = cls._require_str(data, "output_dir", ctx)
        level = cls._require_str(data, "level", ctx).upper()
        if level not in VALID_LOG_LEVELS:
            raise ConfigValidationError(
                f"{ctx}.level inválido ('{level}'). Valores permitidos: "
                f"{sorted(VALID_LOG_LEVELS)}."
            )
        csv_flush_interval_s = cls._require_number(
            data, "csv_flush_interval_s", ctx, min_val=0.1, max_val=60.0
        )
        save_frames = cls._require_bool(data, "save_frames", ctx)

        return LoggingConfig(
            output_dir=output_dir,
            level=level,
            csv_flush_interval_s=csv_flush_interval_s,
            save_frames=save_frames,
        )

    # ------------------------------------------------------------------
    # Parsers de missões (Projeto 1 e Projeto 2)
    # ------------------------------------------------------------------

    @classmethod
    def _parse_square_mission(cls, data: Mapping[str, Any]) -> SquareMissionConfig:
        ctx = "mission(square_flight)"
        name = cls._require_str(data, "name", ctx)
        takeoff_altitude_m = cls._require_number(
            data, "takeoff_altitude_m", ctx, min_val=0.3, max_val=5.0
        )
        altitude_tolerance_m = cls._require_number(
            data, "altitude_tolerance_m", ctx, min_val=0.01, max_val=1.0
        )
        square_side_m = cls._require_number(
            data, "square_side_m", ctx, min_val=0.2, max_val=10.0
        )
        hold_duration_s = cls._require_number(
            data, "hold_duration_s", ctx, min_val=1.0, max_val=600.0
        )

        raw_waypoints = data.get("waypoints")
        if not isinstance(raw_waypoints, list) or len(raw_waypoints) == 0:
            raise ConfigValidationError(f"{ctx}.waypoints deve ser uma lista não vazia.")

        waypoints: list[Waypoint] = []
        seen_names: set[str] = set()
        for idx, item in enumerate(raw_waypoints):
            wp_ctx = f"{ctx}.waypoints[{idx}]"
            if not isinstance(item, Mapping):
                raise ConfigValidationError(f"{wp_ctx} deve ser um mapeamento YAML.")
            wp_name = cls._require_str(item, "name", wp_ctx)
            if wp_name in seen_names:
                raise ConfigValidationError(f"{wp_ctx}: nome de vértice duplicado '{wp_name}'.")
            seen_names.add(wp_name)
            wp_pos = cls._parse_vector3d(item.get("position"), f"{wp_ctx}.position")
            wp_hold = (
                cls._require_number(item, "hold_duration_s", wp_ctx, min_val=0.0, max_val=600.0)
                if "hold_duration_s" in item
                else hold_duration_s
            )
            waypoints.append(Waypoint(name=wp_name, position=wp_pos, hold_duration_s=wp_hold))

        return_point = cls._parse_vector3d(data.get("return_point"), f"{ctx}.return_point")
        hold_on_return = cls._require_bool(data, "hold_on_return", ctx)
        xy_tolerance_m = cls._require_number(
            data, "xy_tolerance_m", ctx, min_val=0.02, max_val=2.0
        )
        hover_max_vxy_mps = cls._require_number(
            data, "hover_max_vxy_mps", ctx, min_val=0.01, max_val=2.0
        )
        hover_max_vz_mps = cls._require_number(
            data, "hover_max_vz_mps", ctx, min_val=0.01, max_val=2.0
        )
        retreat_distance_m = cls._require_number(
            data, "retreat_distance_m", ctx, min_val=0.0, max_val=3.0
        )
        soft_landing_max_vz_mps = cls._require_number(
            data, "soft_landing_max_vz_mps", ctx, min_val=0.05, max_val=1.0
        )
        wait_recovery_timeout_s = cls._require_number(
            data, "wait_recovery_timeout_s", ctx, min_val=0.5, max_val=120.0
        )

        ctrl_data = cls._require_mapping(data, "control", ctx)
        ctrl_ctx = f"{ctx}.control"
        control = SquareControlConfig(
            kp_xy=cls._require_number(ctrl_data, "kp_xy", ctrl_ctx, min_val=0.01, max_val=10.0),
            kp_z=cls._require_number(ctrl_data, "kp_z", ctrl_ctx, min_val=0.01, max_val=10.0),
            kp_yaw=cls._require_number(ctrl_data, "kp_yaw", ctrl_ctx, min_val=0.01, max_val=10.0),
        )

        return SquareMissionConfig(
            mission_type=MissionType.SQUARE_FLIGHT,
            name=name,
            takeoff_altitude_m=takeoff_altitude_m,
            altitude_tolerance_m=altitude_tolerance_m,
            square_side_m=square_side_m,
            waypoints=tuple(waypoints),
            return_point=return_point,
            hold_on_return=hold_on_return,
            xy_tolerance_m=xy_tolerance_m,
            hover_max_vxy_mps=hover_max_vxy_mps,
            hover_max_vz_mps=hover_max_vz_mps,
            hold_duration_s=hold_duration_s,
            retreat_distance_m=retreat_distance_m,
            soft_landing_max_vz_mps=soft_landing_max_vz_mps,
            wait_recovery_timeout_s=wait_recovery_timeout_s,
            control=control,
        )

    @classmethod
    def _parse_balloon_mission(cls, data: Mapping[str, Any]) -> BalloonMissionConfig:
        ctx = "mission(balloon_search)"
        name = cls._require_str(data, "name", ctx)
        takeoff_altitude_m = cls._require_number(
            data, "takeoff_altitude_m", ctx, min_val=0.3, max_val=5.0
        )
        altitude_tolerance_m = cls._require_number(
            data, "altitude_tolerance_m", ctx, min_val=0.01, max_val=1.0
        )
        hold_duration_s = cls._require_number(
            data, "hold_duration_s", ctx, min_val=1.0, max_val=600.0
        )
        target_distance_min_m = cls._require_number(
            data, "target_distance_min_m", ctx, min_val=0.0, max_val=2.0
        )
        target_distance_max_m = cls._require_number(
            data, "target_distance_max_m", ctx, min_val=0.01, max_val=2.0
        )
        if target_distance_min_m >= target_distance_max_m:
            raise ConfigValidationError(
                f"{ctx}: target_distance_min_m ({target_distance_min_m}) deve ser menor que "
                f"target_distance_max_m ({target_distance_max_m})."
            )

        retreat_distance_m = cls._require_number(
            data, "retreat_distance_m", ctx, min_val=0.1, max_val=3.0
        )
        soft_landing_max_vz_mps = cls._require_number(
            data, "soft_landing_max_vz_mps", ctx, min_val=0.05, max_val=1.0
        )
        wait_recovery_timeout_s = cls._require_number(
            data, "wait_recovery_timeout_s", ctx, min_val=0.5, max_val=120.0
        )

        target_colors = cls._require_str_list(data, "target_colors", ctx, allow_empty=False)
        non_target_colors = cls._require_str_list(data, "non_target_colors", ctx, allow_empty=True)

        overlap = set(target_colors) & set(non_target_colors)
        if overlap:
            raise ConfigValidationError(
                f"{ctx}: cores presentes simultaneamente em target_colors e non_target_colors: "
                f"{sorted(overlap)}."
            )

        hsv_raw = cls._require_mapping(data, "color_hsv_ranges", ctx)
        color_hsv_ranges: dict[str, tuple[HSVRange, ...]] = {}
        for color_name, intervals in hsv_raw.items():
            if not isinstance(color_name, str) or not color_name.strip():
                raise ConfigValidationError(f"{ctx}.color_hsv_ranges: nome de cor inválido.")
            color_key = color_name.strip().lower()
            color_hsv_ranges[color_key] = cls._parse_hsv_intervals(
                intervals, f"{ctx}.color_hsv_ranges.{color_key}"
            )

        for required_color in (*target_colors, *non_target_colors):
            if required_color not in color_hsv_ranges:
                raise ConfigValidationError(
                    f"{ctx}.color_hsv_ranges: faixa HSV ausente para a cor '{required_color}'."
                )

        perc_data = cls._require_mapping(data, "perception", ctx)
        perc_ctx = f"{ctx}.perception"
        morph_kernel_size = cls._require_int(
            perc_data, "morph_kernel_size", perc_ctx, min_val=1, max_val=31
        )
        if morph_kernel_size % 2 == 0:
            raise ConfigValidationError(
                f"{perc_ctx}.morph_kernel_size ({morph_kernel_size}) deve ser um inteiro ímpar."
            )
        perception = BalloonPerceptionConfig(
            min_radius_px=cls._require_int(
                perc_data, "min_radius_px", perc_ctx, min_val=1, max_val=1000
            ),
            min_contour_area_px=cls._require_number(
                perc_data, "min_contour_area_px", perc_ctx, min_val=1.0
            ),
            morph_kernel_size=morph_kernel_size,
            border_margin_px=cls._require_int(
                perc_data, "border_margin_px", perc_ctx, min_val=0, max_val=200
            ),
            close_range_area_ratio=cls._require_number(
                perc_data, "close_range_area_ratio", perc_ctx, min_val=0.05, max_val=1.0
            ),
        )

        est_data = cls._require_mapping(data, "estimation", ctx)
        est_ctx = f"{ctx}.estimation"
        estimation = BalloonEstimationConfig(
            balloon_diameter_m=cls._require_number(
                est_data, "balloon_diameter_m", est_ctx, min_val=0.05, max_val=2.0
            ),
            balloon_diameter_uncertainty_m=cls._require_number(
                est_data, "balloon_diameter_uncertainty_m", est_ctx, min_val=0.0, max_val=0.5
            ),
            focal_length_px=cls._require_number(
                est_data, "focal_length_px", est_ctx, min_val=50.0, max_val=10000.0
            ),
            camera_to_prop_offset_m=cls._require_number(
                est_data, "camera_to_prop_offset_m", est_ctx, min_val=0.0, max_val=1.0
            ),
            radius_uncertainty_px=cls._require_number(
                est_data, "radius_uncertainty_px", est_ctx, min_val=0.0, max_val=100.0
            ),
            moving_average_window=cls._require_int(
                est_data, "moving_average_window", est_ctx, min_val=1, max_val=50
            ),
        )

        search_data = cls._require_mapping(data, "search", ctx)
        search_ctx = f"{ctx}.search"
        search = BalloonSearchParamsConfig(
            yaw_step_radps=cls._require_number(
                search_data, "yaw_step_radps", search_ctx, min_val=0.05, max_val=2.0
            ),
            full_scan_timeout_s=cls._require_number(
                search_data, "full_scan_timeout_s", search_ctx, min_val=2.0, max_val=300.0
            ),
            max_search_cycles_without_target=cls._require_int(
                search_data, "max_search_cycles_without_target", search_ctx, min_val=1, max_val=20
            ),
            min_confirmation_frames=cls._require_int(
                search_data, "min_confirmation_frames", search_ctx, min_val=1, max_val=30
            ),
            completed_target_exclusion_radius_m=cls._require_number(
                search_data,
                "completed_target_exclusion_radius_m",
                search_ctx,
                min_val=0.1,
                max_val=5.0,
            ),
        )

        ctrl_data = cls._require_mapping(data, "control", ctx)
        ctrl_ctx = f"{ctx}.control"
        control = BalloonControlConfig(
            kp_forward=cls._require_number(
                ctrl_data, "kp_forward", ctrl_ctx, min_val=0.01, max_val=10.0
            ),
            kp_lateral=cls._require_number(
                ctrl_data, "kp_lateral", ctrl_ctx, min_val=0.01, max_val=10.0
            ),
            kp_vertical=cls._require_number(
                ctrl_data, "kp_vertical", ctrl_ctx, min_val=0.01, max_val=10.0
            ),
            kp_yaw=cls._require_number(
                ctrl_data, "kp_yaw", ctrl_ctx, min_val=0.01, max_val=10.0
            ),
            approach_slowdown_distance_m=cls._require_number(
                ctrl_data, "approach_slowdown_distance_m", ctrl_ctx, min_val=0.05, max_val=3.0
            ),
            approach_max_vxy_mps=cls._require_number(
                ctrl_data, "approach_max_vxy_mps", ctrl_ctx, min_val=0.02, max_val=2.0
            ),
        )

        return BalloonMissionConfig(
            mission_type=MissionType.BALLOON_SEARCH,
            name=name,
            takeoff_altitude_m=takeoff_altitude_m,
            altitude_tolerance_m=altitude_tolerance_m,
            hold_duration_s=hold_duration_s,
            target_distance_min_m=target_distance_min_m,
            target_distance_max_m=target_distance_max_m,
            retreat_distance_m=retreat_distance_m,
            soft_landing_max_vz_mps=soft_landing_max_vz_mps,
            wait_recovery_timeout_s=wait_recovery_timeout_s,
            target_colors=target_colors,
            non_target_colors=non_target_colors,
            color_hsv_ranges=color_hsv_ranges,
            perception=perception,
            estimation=estimation,
            search=search,
            control=control,
        )

    # ------------------------------------------------------------------
    # Validações cruzadas entre sistema e missão
    # ------------------------------------------------------------------

    @classmethod
    def _validate_cross_constraints(
        cls,
        system_cfg: SystemConfig,
        mission_cfg: MissionConfig,
    ) -> None:
        vol = system_cfg.safety.safe_volume
        if not (vol.z_min_m < mission_cfg.takeoff_altitude_m < vol.z_max_m):
            raise ConfigValidationError(
                f"takeoff_altitude_m ({mission_cfg.takeoff_altitude_m} m) fora do volume "
                f"seguro vertical ({vol.z_min_m} m .. {vol.z_max_m} m)."
            )

        if isinstance(mission_cfg, SquareMissionConfig):
            for wp in mission_cfg.waypoints:
                cls._assert_inside_safe_volume(wp.position, vol, f"waypoint '{wp.name}'")
            cls._assert_inside_safe_volume(mission_cfg.return_point, vol, "return_point")

        if isinstance(mission_cfg, BalloonMissionConfig):
            if mission_cfg.control.approach_max_vxy_mps > system_cfg.safety.max_vxy_mps:
                raise ConfigValidationError(
                    f"mission.control.approach_max_vxy_mps "
                    f"({mission_cfg.control.approach_max_vxy_mps} m/s) excede "
                    f"system.safety.max_vxy_mps ({system_cfg.safety.max_vxy_mps} m/s)."
                )

    @staticmethod
    def _assert_inside_safe_volume(
        point: Vector3D,
        vol: SafeVolumeConfig,
        label: str,
    ) -> None:
        margin = vol.obstacle_margin_m
        x_low, x_high = vol.x_min_m + margin, vol.x_max_m - margin
        y_low, y_high = vol.y_min_m + margin, vol.y_max_m - margin
        if not (
            x_low <= point.x <= x_high
            and y_low <= point.y <= y_high
            and vol.z_min_m <= point.z <= vol.z_max_m
        ):
            raise ConfigValidationError(
                f"{label} {point.as_tuple()} viola o volume seguro com margem "
                f"(x∈[{x_low:.2f}, {x_high:.2f}], y∈[{y_low:.2f}, {y_high:.2f}], "
                f"z∈[{vol.z_min_m:.2f}, {vol.z_max_m:.2f}])."
            )

    # ------------------------------------------------------------------
    # Utilitários de leitura e validação primitiva
    # ------------------------------------------------------------------

    @staticmethod
    def _read_yaml_mapping(path: Path, label: str) -> Mapping[str, Any]:
        if not path.exists():
            raise ConfigValidationError(f"Arquivo de configuração de {label} não encontrado: {path}")
        if not path.is_file():
            raise ConfigValidationError(f"Caminho de configuração de {label} não é um arquivo: {path}")
        try:
            content = path.read_text(encoding="utf-8")
            parsed = yaml.safe_load(content)
        except (OSError, yaml.YAMLError) as exc:
            raise ConfigValidationError(
                f"Falha ao ler/analisar YAML de {label} ({path}): {exc}"
            ) from exc

        if not isinstance(parsed, Mapping):
            raise ConfigValidationError(
                f"Raiz do YAML de {label} ({path}) deve ser um mapeamento chave-valor."
            )
        return parsed

    @staticmethod
    def _require_mapping(data: Mapping[str, Any], key: str, ctx: str) -> Mapping[str, Any]:
        if key not in data:
            raise ConfigValidationError(f"Campo obrigatório ausente: {ctx}.{key}")
        value = data[key]
        if not isinstance(value, Mapping):
            raise ConfigValidationError(f"{ctx}.{key} deve ser um mapeamento YAML.")
        return value

    @staticmethod
    def _require_str(data: Mapping[str, Any], key: str, ctx: str) -> str:
        if key not in data:
            raise ConfigValidationError(f"Campo obrigatório ausente: {ctx}.{key}")
        value = data[key]
        if not isinstance(value, str) or not value.strip():
            raise ConfigValidationError(f"{ctx}.{key} deve ser uma string não vazia.")
        return value.strip()

    @staticmethod
    def _require_bool(data: Mapping[str, Any], key: str, ctx: str) -> bool:
        if key not in data:
            raise ConfigValidationError(f"Campo obrigatório ausente: {ctx}.{key}")
        value = data[key]
        if not isinstance(value, bool):
            raise ConfigValidationError(f"{ctx}.{key} deve ser booleano (true/false).")
        return value

    @staticmethod
    def _require_int(
        data: Mapping[str, Any],
        key: str,
        ctx: str,
        min_val: int | None = None,
        max_val: int | None = None,
    ) -> int:
        if key not in data:
            raise ConfigValidationError(f"Campo obrigatório ausente: {ctx}.{key}")
        value = data[key]
        if isinstance(value, bool) or not isinstance(value, int):
            raise ConfigValidationError(f"{ctx}.{key} deve ser um número inteiro.")
        if min_val is not None and value < min_val:
            raise ConfigValidationError(f"{ctx}.{key} ({value}) deve ser >= {min_val}.")
        if max_val is not None and value > max_val:
            raise ConfigValidationError(f"{ctx}.{key} ({value}) deve ser <= {max_val}.")
        return value

    @staticmethod
    def _require_number(
        data: Mapping[str, Any],
        key: str,
        ctx: str,
        min_val: float | None = None,
        max_val: float | None = None,
    ) -> float:
        if key not in data:
            raise ConfigValidationError(f"Campo obrigatório ausente: {ctx}.{key}")
        value = data[key]
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            raise ConfigValidationError(f"{ctx}.{key} deve ser numérico.")
        fval = float(value)
        if min_val is not None and fval < min_val:
            raise ConfigValidationError(f"{ctx}.{key} ({fval}) deve ser >= {min_val}.")
        if max_val is not None and fval > max_val:
            raise ConfigValidationError(f"{ctx}.{key} ({fval}) deve ser <= {max_val}.")
        return fval

    @staticmethod
    def _require_str_list(
        data: Mapping[str, Any],
        key: str,
        ctx: str,
        allow_empty: bool = False,
    ) -> tuple[str, ...]:
        if key not in data:
            raise ConfigValidationError(f"Campo obrigatório ausente: {ctx}.{key}")
        value = data[key]
        if not isinstance(value, list):
            raise ConfigValidationError(f"{ctx}.{key} deve ser uma lista de strings.")
        if not allow_empty and len(value) == 0:
            raise ConfigValidationError(f"{ctx}.{key} não pode ser vazia.")
        result: list[str] = []
        for idx, item in enumerate(value):
            if not isinstance(item, str) or not item.strip():
                raise ConfigValidationError(f"{ctx}.{key}[{idx}] deve ser uma string não vazia.")
            normalized = item.strip().lower()
            if normalized in result:
                raise ConfigValidationError(f"{ctx}.{key} contém cor duplicada: '{normalized}'.")
            result.append(normalized)
        return tuple(result)

    @staticmethod
    def _parse_vector3d(raw: Any, ctx: str) -> Vector3D:
        if not isinstance(raw, Sequence) or isinstance(raw, (str, bytes)) or len(raw) != 3:
            raise ConfigValidationError(f"{ctx} deve ser uma lista de 3 números [x, y, z].")
        coords: list[float] = []
        for idx, val in enumerate(raw):
            if isinstance(val, bool) or not isinstance(val, (int, float)):
                raise ConfigValidationError(f"{ctx}[{idx}] deve ser numérico.")
            coords.append(float(val))
        return Vector3D(x=coords[0], y=coords[1], z=coords[2])

    @classmethod
    def _parse_hsv_intervals(cls, raw: Any, ctx: str) -> tuple[HSVRange, ...]:
        if not isinstance(raw, list) or len(raw) == 0:
            raise ConfigValidationError(
                f"{ctx} deve ser uma lista não vazia de intervalos [[H,S,V], [H,S,V]]."
            )
        ranges: list[HSVRange] = []
        for idx, pair in enumerate(raw):
            p_ctx = f"{ctx}[{idx}]"
            if not isinstance(pair, list) or len(pair) != 2:
                raise ConfigValidationError(f"{p_ctx} deve conter exatamente [lower, upper].")
            lower = cls._parse_hsv_triplet(pair[0], f"{p_ctx}.lower")
            upper = cls._parse_hsv_triplet(pair[1], f"{p_ctx}.upper")
            if lower[0] > upper[0] or lower[1] > upper[1] or lower[2] > upper[2]:
                raise ConfigValidationError(
                    f"{p_ctx}: limite inferior {lower} não pode exceder superior {upper}."
                )
            ranges.append(HSVRange(lower=lower, upper=upper))
        return tuple(ranges)

    @staticmethod
    def _parse_hsv_triplet(raw: Any, ctx: str) -> tuple[int, int, int]:
        if not isinstance(raw, list) or len(raw) != 3:
            raise ConfigValidationError(f"{ctx} deve ser uma lista [H, S, V] de 3 inteiros.")
        vals: list[int] = []
        limits = ((0, 179, "H"), (0, 255, "S"), (0, 255, "V"))
        for idx, (low, high, ch) in enumerate(limits):
            val = raw[idx]
            if isinstance(val, bool) or not isinstance(val, int):
                raise ConfigValidationError(f"{ctx}.{ch} deve ser um inteiro.")
            if not (low <= val <= high):
                raise ConfigValidationError(
                    f"{ctx}.{ch} ({val}) fora da faixa do OpenCV [{low}, {high}]."
                )
            vals.append(val)
        return (vals[0], vals[1], vals[2])
