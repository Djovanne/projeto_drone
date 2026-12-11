"""Modelos de dados estruturados (dataclasses e enums) do sistema de controle do drone.

Todas as grandezas físicas seguem o Sistema Internacional (SI):
- Distâncias e posições em metros (m), no referencial local com origem no ponto inicial,
  x e y no plano do piso e z positivo para cima.
- Velocidades lineares em metros por segundo (m/s).
- Ângulos em radianos (rad) e taxas angulares em radianos por segundo (rad/s).
- Tempos e carimbos de tempo (timestamp) em segundos (s).
"""

from __future__ import annotations

from dataclasses import dataclass, field
from enum import Enum
import math
import time
from typing import Any, Mapping, Optional, Union


# ---------------------------------------------------------------------------
# Enumerações de domínio
# ---------------------------------------------------------------------------


class BackendType(str, Enum):
    """Backend de comunicação/execução do drone selecionado via YAML."""

    SIMULATION = "simulation"
    DJI_ANDROID = "dji_android"


class MissionType(str, Enum):
    """Tipos de missão suportados pela arquitetura compartilhada."""

    SQUARE_FLIGHT = "square_flight"
    BALLOON_SEARCH = "balloon_search"


class FlightState(str, Enum):
    """Estado de voo reportado pelo drone ou simulador."""

    DISCONNECTED = "DISCONNECTED"
    IDLE = "IDLE"
    TAKING_OFF = "TAKING_OFF"
    FLYING = "FLYING"
    HOVERING = "HOVERING"
    LANDING = "LANDING"
    LANDED = "LANDED"
    EMERGENCY = "EMERGENCY"


class ConnectionState(str, Enum):
    """Estado da conexão de rede PC <-> Android (ou backend simulado)."""

    DISCONNECTED = "DISCONNECTED"
    LISTENING = "LISTENING"
    CONNECTED = "CONNECTED"
    TIMEOUT = "TIMEOUT"
    ERROR = "ERROR"


class SafetySeverity(str, Enum):
    """Severidade de avaliação produzida pelo SafetySupervisor."""

    OK = "OK"
    WARNING = "WARNING"
    CRITICAL = "CRITICAL"


class FailureReason(str, Enum):
    """Causas padronizadas de falha ou violação de segurança."""

    NONE = "none"
    OPERATOR_ABORT = "operator_abort"
    MANUAL_OVERRIDE = "manual_override"
    BATTERY_CRITICAL = "battery_critical"
    COMM_LOST = "comm_lost"
    TELEMETRY_STALE = "telemetry_stale"
    TELEMETRY_INVALID = "telemetry_invalid"
    OUT_OF_SAFE_VOLUME = "out_of_safe_volume"
    OBSTACLE_TOO_CLOSE = "obstacle_too_close"
    SPEED_LIMIT_EXCEEDED = "speed_limit_exceeded"
    MISSION_TIMEOUT = "mission_timeout"
    COLLISION_RISK = "collision_risk"
    CONFIG_INVALID = "config_invalid"
    INTERNAL_ERROR = "internal_error"


class DistanceEstimateMethod(str, Enum):
    """Método utilizado para estimar a distância até o balão."""

    APPARENT_SIZE = "apparent_size"
    BORDER_FALLBACK = "border_fallback"
    INVALID = "invalid"


# ---------------------------------------------------------------------------
# Estruturas espaciais, comandos, telemetria e visão
# ---------------------------------------------------------------------------


@dataclass(frozen=True)
class Vector3D:
    """Vetor 3D no referencial local da sala (em metros)."""

    x: float
    y: float
    z: float

    def distance_xy(self, other: Vector3D) -> float:
        """Distância euclidiana no plano horizontal (x, y), em metros."""
        return math.hypot(self.x - other.x, self.y - other.y)

    def distance_3d(self, other: Vector3D) -> float:
        """Distância euclidiana 3D, em metros."""
        return math.sqrt(
            (self.x - other.x) ** 2
            + (self.y - other.y) ** 2
            + (self.z - other.z) ** 2
        )

    def as_tuple(self) -> tuple[float, float, float]:
        """Retorna as coordenadas como tupla (x, y, z)."""
        return (self.x, self.y, self.z)


@dataclass(frozen=True)
class Waypoint:
    """Vértice ou ponto de referência da missão com tempo de permanência."""

    name: str
    position: Vector3D
    hold_duration_s: float = 60.0


@dataclass(frozen=True)
class VelocityCommand:
    """Comando de velocidade enviado à DroneInterface (unidades SI)."""

    vx: float = 0.0
    vy: float = 0.0
    vz: float = 0.0
    yaw_rate: float = 0.0
    timestamp: float = field(default_factory=time.time)

    @classmethod
    def zero(cls, timestamp: Optional[float] = None) -> VelocityCommand:
        """Cria um comando de velocidade nula (voo pairado)."""
        return cls(
            vx=0.0,
            vy=0.0,
            vz=0.0,
            yaw_rate=0.0,
            timestamp=time.time() if timestamp is None else timestamp,
        )

    @property
    def horizontal_speed(self) -> float:
        """Módulo da velocidade horizontal comandada (m/s)."""
        return math.hypot(self.vx, self.vy)


@dataclass(frozen=True)
class Telemetry:
    """Amostra de telemetria da aeronave no referencial local."""

    x: float
    y: float
    z: float
    vx: float
    vy: float
    vz: float
    roll: float
    pitch: float
    yaw: float
    battery_pct: float
    flight_state: FlightState
    timestamp: float
    position_valid: bool = True
    manual_override: bool = False
    manual_override_reason: str = ""
    virtual_stick_enabled: Optional[bool] = None

    @property
    def position(self) -> Vector3D:
        """Posição atual (x, y, z) em metros."""
        return Vector3D(self.x, self.y, self.z)

    @property
    def altitude_m(self) -> float:
        """Altitude atual em relação ao piso (m)."""
        return self.z

    @property
    def horizontal_speed(self) -> float:
        """Módulo da velocidade horizontal atual (m/s)."""
        return math.hypot(self.vx, self.vy)

    @property
    def vertical_speed(self) -> float:
        """Módulo da velocidade vertical atual (m/s)."""
        return abs(self.vz)

    def age_s(self, now: Optional[float] = None) -> float:
        """Idade da telemetria em segundos em relação a `now`."""
        reference = time.time() if now is None else now
        return max(0.0, reference - self.timestamp)


@dataclass(frozen=True)
class CameraFrame:
    """Frame de imagem adquirido da câmera do drone ou simulador."""

    image: Any  # numpy.ndarray BGR (H, W, 3)
    timestamp: float
    width: int
    height: int
    frame_id: int = 0


@dataclass(frozen=True)
class HSVRange:
    """Intervalo HSV do OpenCV (H em [0, 179], S e V em [0, 255])."""

    lower: tuple[int, int, int]
    upper: tuple[int, int, int]


@dataclass(frozen=True)
class BalloonDetection:
    """Detecção de um balão em coordenadas de imagem (pixels)."""

    color: str
    is_target: bool
    center_x_px: float
    center_y_px: float
    radius_px: float
    area_px: float
    touches_border: bool = False
    confidence: float = 1.0
    timestamp: float = 0.0


@dataclass(frozen=True)
class DistanceEstimate:
    """Estimativa de distância até a superfície do balão a partir do envelope do drone."""

    distance_m: Optional[float]
    uncertainty_m: Optional[float]
    valid: bool
    method: DistanceEstimateMethod = DistanceEstimateMethod.APPARENT_SIZE
    center_offset_x_norm: float = 0.0
    center_offset_y_norm: float = 0.0
    timestamp: float = 0.0


@dataclass(frozen=True)
class PerceptionResult:
    """Saída estruturada do pipeline de percepção/estimação para consumo pela estratégia.

    Passada opcionalmente (`perception_data: Optional[PerceptionResult] = None`) à
    interface `MissionStrategy`, permitindo que `SquareFlightMission` a ignore e
    `BalloonSearchMission` a consuma sem acoplar `MissionManager`.
    """

    timestamp: float
    detections: tuple[BalloonDetection, ...] = ()
    selected_target: Optional[BalloonDetection] = None
    distance_estimate: Optional[DistanceEstimate] = None
    frame_width: int = 0
    frame_height: int = 0
    valid: bool = True

    @property
    def has_target(self) -> bool:
        """Indica se há um balão-alvo selecionado nesta leitura."""
        return self.selected_target is not None


# ---------------------------------------------------------------------------
# Estruturas de supervisão de segurança
# ---------------------------------------------------------------------------


@dataclass(frozen=True)
class SafetyViolation:
    """Registro individual de alerta ou violação detectada pelo SafetySupervisor."""

    reason: FailureReason
    severity: SafetySeverity
    message: str
    timestamp: float = field(default_factory=time.time)


@dataclass(frozen=True)
class SafetyStatus:
    """Resultado consolidado da avaliação de segurança em um ciclo."""

    is_safe: bool
    commands_allowed: bool
    severity: SafetySeverity
    violations: tuple[SafetyViolation, ...] = ()
    requires_auto_land: bool = False
    timestamp: float = field(default_factory=time.time)


# ---------------------------------------------------------------------------
# Modelos de configuração carregados a partir de YAML
# ---------------------------------------------------------------------------


@dataclass(frozen=True)
class SafeVolumeConfig:
    """Limites físicos da sala de voo e margem mínima para obstáculos (R06)."""

    x_min_m: float
    x_max_m: float
    y_min_m: float
    y_max_m: float
    z_min_m: float
    z_max_m: float
    obstacle_margin_m: float


@dataclass(frozen=True)
class NetworkConfig:
    """Parâmetros da ponte TCP/Wi-Fi entre PC (servidor) e app Android (cliente)."""

    host: str
    port: int
    watchdog_timeout_s: float
    connect_timeout_s: float
    heartbeat_interval_s: float
    frame_width: int
    frame_height: int


@dataclass(frozen=True)
class SafetyConfig:
    """Limites operacionais e de segurança monitorados pelo SafetySupervisor."""

    safe_volume: SafeVolumeConfig
    min_battery_pct: float
    warning_battery_pct: float
    max_mission_time_s: float
    telemetry_timeout_s: float
    max_vxy_mps: float
    max_vz_mps: float
    approach_max_vxy_mps: float
    approach_max_vz_mps: float
    max_yaw_rate_radps: float
    max_accel_mps2: float
    wait_recovery_timeout_s: float
    soft_landing_max_vz_mps: float
    auto_land_on_critical_failure: bool


@dataclass(frozen=True)
class LoggingConfig:
    """Configuração de registro não bloqueante em CSV e logs estruturados."""

    output_dir: str
    level: str
    csv_flush_interval_s: float
    save_frames: bool


@dataclass(frozen=True)
class SystemConfig:
    """Configuração global do sistema (`config/system.yaml`)."""

    backend: BackendType
    loop_hz: float
    network: NetworkConfig
    safety: SafetyConfig
    logging: LoggingConfig


@dataclass(frozen=True)
class SquareControlConfig:
    """Ganhos do controlador de posição para o Projeto 1."""

    kp_xy: float
    kp_z: float
    kp_yaw: float


@dataclass(frozen=True)
class SquareMissionConfig:
    """Configuração do Projeto 1 — Voo quadrado de familiarização (P01–P06, T01)."""

    mission_type: MissionType
    name: str
    takeoff_altitude_m: float
    altitude_tolerance_m: float
    square_side_m: float
    waypoints: tuple[Waypoint, ...]
    return_point: Vector3D
    hold_on_return: bool
    xy_tolerance_m: float
    hover_max_vxy_mps: float
    hover_max_vz_mps: float
    hold_duration_s: float
    retreat_distance_m: float
    soft_landing_max_vz_mps: float
    wait_recovery_timeout_s: float
    control: SquareControlConfig


@dataclass(frozen=True)
class BalloonPerceptionConfig:
    """Parâmetros de detecção OpenCV por cor em espaço HSV (R02)."""

    min_radius_px: int
    min_contour_area_px: float
    morph_kernel_size: int
    border_margin_px: int
    close_range_area_ratio: float


@dataclass(frozen=True)
class BalloonEstimationConfig:
    """Parâmetros de estimação de distância aparente e incerteza (R05)."""

    balloon_diameter_m: float
    balloon_diameter_uncertainty_m: float
    focal_length_px: float
    camera_to_prop_offset_m: float
    radius_uncertainty_px: float
    moving_average_window: int


@dataclass(frozen=True)
class BalloonSearchParamsConfig:
    """Parâmetros da estratégia de busca e seleção de balões."""

    yaw_step_radps: float
    full_scan_timeout_s: float
    max_search_cycles_without_target: int
    min_confirmation_frames: int
    completed_target_exclusion_radius_m: float


@dataclass(frozen=True)
class BalloonControlConfig:
    """Ganhos e limites do controlador de aproximação aos balões."""

    kp_forward: float
    kp_lateral: float
    kp_vertical: float
    kp_yaw: float
    approach_slowdown_distance_m: float
    approach_max_vxy_mps: float


@dataclass(frozen=True)
class BalloonMissionConfig:
    """Configuração do Projeto 2 — Busca e aproximação de balões (R01–R09)."""

    mission_type: MissionType
    name: str
    takeoff_altitude_m: float
    altitude_tolerance_m: float
    hold_duration_s: float
    target_distance_min_m: float
    target_distance_max_m: float
    retreat_distance_m: float
    soft_landing_max_vz_mps: float
    wait_recovery_timeout_s: float
    target_colors: tuple[str, ...]
    non_target_colors: tuple[str, ...]
    color_hsv_ranges: Mapping[str, tuple[HSVRange, ...]]
    perception: BalloonPerceptionConfig
    estimation: BalloonEstimationConfig
    search: BalloonSearchParamsConfig
    control: BalloonControlConfig


MissionConfig = Union[SquareMissionConfig, BalloonMissionConfig]


@dataclass(frozen=True)
class AppConfig:
    """Configuração completa validada para execução da aplicação."""

    system: SystemConfig
    mission: MissionConfig
    system_config_path: str
    mission_config_path: str
