from dataclasses import dataclass
from enum import Enum


class MissionState(str, Enum):
    PREFLIGHT = "PREFLIGHT"
    ABORT = "ABORT"
    S1_GATES = "S1_GATES"
    S2_APPROACH_BK = "S2_APPROACH_BK"
    S2_PASS_BK = "S2_PASS_BK"
    S2_ARC_TO_BE = "S2_ARC_TO_BE"
    SEARCH = "SEARCH"
    S3_APPROACH_BE = "S3_APPROACH_BE"
    S3_CONTACT_STOP = "S3_CONTACT_STOP"
    DONE = "DONE"
    SAFE_STOP = "SAFE_STOP"


@dataclass(frozen=True)
class Detection:
    label: str
    confidence: float
    x: float
    y: float
    width: float
    height: float
    tracked: bool = False

    @property
    def center_x(self) -> float:
        return self.x + self.width / 2

    @property
    def area(self) -> float:
        return self.width * self.height


@dataclass(frozen=True)
class MissionTransition:
    at: float
    previous: MissionState
    current: MissionState
    reason: str = ""


@dataclass(frozen=True)
class MissionDecision:
    state: MissionState
    target_x: float | None
    target_label: str | None
    speed_hint: float
    steer_bias: float = 0.0
    stop: bool = False
    photo_taken: bool = False
    reason: str = ""
    distance_m: float | None = None


@dataclass(frozen=True)
class VehicleTelemetry:
    heartbeat_ok: bool = False
    gps_fix_type: int = 0
    hdop: float | None = None
    latitude: float | None = None
    longitude: float | None = None
    heading_deg: float | None = None
    speed_mps: float | None = None
    battery_remaining_pct: int | None = None
    gps_age_s: float | None = None
    battery_age_s: float | None = None
    manual_override_active: bool = False
    timestamp: float = 0.0
    autopilot_id: int | None = None
    vehicle_type_id: int | None = None
    custom_mode: int | None = None
    firmware_version: str | None = None
    rc_channels: tuple[int | None, ...] = ()
    servo_outputs: tuple[int | None, ...] = ()
