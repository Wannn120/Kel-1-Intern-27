from dataclasses import dataclass
import math

from usv.types import VehicleTelemetry


EARTH_RADIUS_M = 6_371_000.0


def distance_m(latitude_a: float, longitude_a: float, latitude_b: float, longitude_b: float) -> float:
    lat_a, lat_b = math.radians(latitude_a), math.radians(latitude_b)
    delta_lat = lat_b - lat_a
    delta_lon = math.radians(longitude_b - longitude_a)
    haversine = math.sin(delta_lat / 2) ** 2 + math.cos(lat_a) * math.cos(lat_b) * math.sin(delta_lon / 2) ** 2
    return 2 * EARTH_RADIUS_M * math.asin(min(1.0, math.sqrt(haversine)))


def bearing_deg(latitude_a: float, longitude_a: float, latitude_b: float, longitude_b: float) -> float:
    lat_a, lat_b = math.radians(latitude_a), math.radians(latitude_b)
    delta_lon = math.radians(longitude_b - longitude_a)
    y = math.sin(delta_lon) * math.cos(lat_b)
    x = math.cos(lat_a) * math.sin(lat_b) - math.sin(lat_a) * math.cos(lat_b) * math.cos(delta_lon)
    return (math.degrees(math.atan2(y, x)) + 360) % 360


@dataclass
class DeadReckoner:
    """Estimate position from the last GPS fix, heading, and speed.

    The plan recommends dead reckoning mainly while GPS is degraded. The
    estimate is intentionally bounded per update so a long pause cannot fling
    the virtual position across the map.
    """

    latitude: float | None = None
    longitude: float | None = None
    last_at: float | None = None
    active: bool = False
    max_dt_s: float = 2.0

    @property
    def position(self) -> tuple[float, float] | None:
        if self.latitude is None or self.longitude is None:
            return None
        return (self.latitude, self.longitude)

    def reset(self) -> None:
        self.latitude = self.longitude = None
        self.last_at = None
        self.active = False

    def update(self, telemetry: VehicleTelemetry, now: float, gps_fresh: bool) -> tuple[float, float] | None:
        if gps_fresh and telemetry.latitude is not None and telemetry.longitude is not None:
            self.latitude, self.longitude = telemetry.latitude, telemetry.longitude
            self.last_at = now
            self.active = False
            return self.position
        if self.last_at is None or self.latitude is None or self.longitude is None:
            return self.position
        dt = min(max(0.0, now - self.last_at), self.max_dt_s)
        self.last_at = now
        if dt <= 0.0 or telemetry.speed_mps is None or telemetry.heading_deg is None:
            return self.position
        distance = max(0.0, telemetry.speed_mps) * dt
        heading = math.radians(telemetry.heading_deg)
        north = distance * math.cos(heading)
        east = distance * math.sin(heading)
        self.latitude += math.degrees(north / EARTH_RADIUS_M)
        scale = max(0.01, math.cos(math.radians(self.latitude)))
        self.longitude += math.degrees(east / (EARTH_RADIUS_M * scale))
        self.active = True
        return self.position
