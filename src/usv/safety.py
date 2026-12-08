from dataclasses import dataclass
import time

from usv.geo import DeadReckoner, bearing_deg, distance_m
from usv.types import MissionDecision, MissionState, VehicleTelemetry


@dataclass(frozen=True)
class RecoveryAction:
    target_x: float | None = None
    speed_hint: float = 0.0
    stop: bool = False
    level: int = 0
    reason: str = ""


@dataclass(frozen=True)
class StallResponse:
    reverse: bool = False
    stop: bool = False
    throttle_pwm: int | None = None
    reason: str = ""


__all__ = ["DeadReckoner", "RecoveryAction", "SafetyMonitor", "StallResponse",
           "bearing_deg", "distance_m"]


class SafetyMonitor:
    def __init__(self, config: dict):
        self.config = config["safety"]
        self.mission_config = config["mission"]
        self.control = config.get("control", {})
        self.home: tuple[float, float] | None = None
        self.last_good_gps: tuple[float, float] | None = None
        self.last_visual_at: float | None = None
        self.last_visual_gps: tuple[float, float] | None = None
        self.last_target_x: float | None = None
        self.last_heading: float | None = None
        self.last_visual_context: tuple[MissionState, str] | None = None
        self.target_wait_started_at: float | None = None
        self.dead_reckoning = DeadReckoner()
        self.stall_started_at: float | None = None
        self.reverse_started_at: float | None = None
        self.reverse_attempts_used = 0
        self.obstacle_started_at: float | None = None
        self.gps_degraded_since: float | None = None

    def establish_home(self, telemetry: VehicleTelemetry) -> None:
        if telemetry.latitude is not None and telemetry.longitude is not None:
            self.home = (telemetry.latitude, telemetry.longitude)
            self.last_good_gps = self.home
        self.last_heading = telemetry.heading_deg

    def check_preflight(self, telemetry: VehicleTelemetry) -> list[str]:
        failures = []
        if self.home is None and telemetry.latitude is not None and telemetry.longitude is not None:
            self.home = (telemetry.latitude, telemetry.longitude)
            self.last_good_gps = self.home
        if not telemetry.heartbeat_ok:
            failures.append("MAVLink heartbeat unavailable")
        if self.config["require_gps_fix"] and telemetry.gps_fix_type < 3:
            failures.append("GPS 3D fix required but unavailable")
        if (self.config["require_gps_fix"] and self.config["max_hdop"] > 0
                and (telemetry.hdop is None or telemetry.hdop > self.config["max_hdop"])):
            failures.append("GPS HDOP unavailable or above configured maximum")
        if (self.config["require_gps_fix"]
                and (telemetry.gps_age_s is None or telemetry.gps_age_s > self.config["telemetry_stale_s"])):
            failures.append("GPS telemetry is stale")
        if self.config["require_battery_telemetry"] and telemetry.battery_remaining_pct is None:
            failures.append("battery telemetry required but unavailable")
        if (self.config["require_battery_telemetry"]
                and (telemetry.battery_age_s is None or telemetry.battery_age_s > self.config["telemetry_stale_s"])):
            failures.append("battery telemetry is stale")
        if (telemetry.battery_remaining_pct is not None
                and telemetry.battery_remaining_pct < self.config["minimum_battery_pct"]):
            failures.append("battery below configured minimum")
        if self.config["geofence_radius_m"] > 0 and self.home is None:
            failures.append("geofence enabled but no home GPS position")
        return failures

    def _gps_usable(self, telemetry: VehicleTelemetry) -> bool:
        """True when runtime GPS data is fresh enough for GPS-based features."""
        if telemetry.gps_fix_type < 3:
            return False
        if telemetry.gps_age_s is None or telemetry.gps_age_s > self.config["telemetry_stale_s"]:
            return False
        if telemetry.latitude is None or telemetry.longitude is None:
            return False
        if (self.config["max_hdop"] > 0 and telemetry.hdop is not None
                and telemetry.hdop > self.config["max_hdop"]):
            return False
        return True

    def update_position(self, telemetry: VehicleTelemetry, now: float) -> tuple[float, float] | None:
        """Return GPS position when fresh, otherwise the dead-reckoned estimate."""
        return self.dead_reckoning.update(telemetry, now, self._gps_usable(telemetry))

    def gps_position(self, telemetry: VehicleTelemetry) -> tuple[float, float] | None:
        """Return the current GPS fix only when it is usable for verification."""
        if self._gps_usable(telemetry):
            return (telemetry.latitude, telemetry.longitude)
        return None

    def check_geofence(self, telemetry: VehicleTelemetry, now: float | None = None) -> str | None:
        """Validate GPS and geofence, allowing a short vision-only grace period.

        The plan says a runtime GPS loss should continue on vision and compass
        if it is safe, disabling GPS-dependent functions. GPS return, stall
        detection, and the geofence all deactivate while degraded; if GPS does
        not return within ``gps_loss_timeout_s`` the mission stops.
        """
        now = time.monotonic() if now is None else now
        if not self._gps_usable(telemetry):
            if not self.config["require_gps_fix"]:
                self.gps_degraded_since = None
                return None
            if self.gps_degraded_since is None:
                self.gps_degraded_since = now
            grace = self.config.get("gps_loss_timeout_s", 10.0)
            if now - self.gps_degraded_since < grace:
                return None
            return "GPS unavailable beyond vision-only grace period"
        self.gps_degraded_since = None
        self.last_good_gps = (telemetry.latitude, telemetry.longitude)
        if self.home and self.config["geofence_radius_m"] > 0:
            distance = distance_m(*self.home, telemetry.latitude, telemetry.longitude)
            if distance > self.config["geofence_radius_m"]:
                return f"geofence exceeded ({distance:.1f} m)"
        return None

    def check_runtime(self, telemetry: VehicleTelemetry, now: float | None = None) -> str | None:
        if telemetry.manual_override_active:
            return "operator manual override activated"
        if self.config["require_battery_telemetry"]:
            if (telemetry.battery_remaining_pct is None or telemetry.battery_age_s is None
                    or telemetry.battery_age_s > self.config["telemetry_stale_s"]):
                return "battery telemetry stale while required"
            if telemetry.battery_remaining_pct < self.config["minimum_battery_pct"]:
                return "battery below configured minimum"
        return self.check_geofence(telemetry, now)

    def check_stall(self, throttle_pwm: int, telemetry: VehicleTelemetry, now: float) -> str | None:
        speed_is_fresh = (telemetry.speed_mps is not None and telemetry.gps_age_s is not None
                          and telemetry.gps_age_s <= self.config["telemetry_stale_s"])
        if (throttle_pwm < self.config["stall_throttle_pwm"] or not speed_is_fresh
                or telemetry.speed_mps > self.config["stall_speed_mps"]):
            self.stall_started_at = None
            return None
        if self.stall_started_at is None:
            self.stall_started_at = now
            return None
        if now - self.stall_started_at >= self.config["stall_timeout_s"]:
            return "vessel stall detected; reverse recovery is disabled or exhausted"
        return None

    def stall_response(self, throttle_pwm: int, telemetry: VehicleTelemetry,
                       now: float) -> StallResponse:
        """Return a bounded reverse pulse or a SAFE_STOP after a stall.

        The plan allows a short reverse pulse only when the thruster supports
        reverse.  ``control.reverse_enabled`` defaults to false, so the safe
        behaviour is unchanged unless the hardware has been verified.
        """
        reverse_enabled = bool(self.control.get("reverse_enabled", False))
        if not reverse_enabled:
            error = self.check_stall(throttle_pwm, telemetry, now)
            return StallResponse(stop=bool(error), reason=error or "")

        attempts = max(1, int(self.control.get("reverse_attempts", 1)))
        pulse_s = max(0.1, float(self.control.get("reverse_pulse_s", 1.0)))
        reverse_pwm = int(self.control.get("reverse_pwm", 1450))
        if self.reverse_started_at is not None:
            if now - self.reverse_started_at < pulse_s:
                return StallResponse(reverse=True, throttle_pwm=reverse_pwm,
                                     reason="stall recovery: bounded reverse pulse")
            self.reverse_started_at = None
            self.reverse_attempts_used += 1
            self.stall_started_at = None

        if self.reverse_attempts_used >= attempts:
            error = self.check_stall(throttle_pwm, telemetry, now)
            if error:
                return StallResponse(
                    stop=True,
                    reason="vessel still stalled after reverse attempt(s); SAFE_STOP",
                )
            return StallResponse()

        error = self.check_stall(throttle_pwm, telemetry, now)
        if error:
            self.reverse_started_at = now
            self.stall_started_at = None
            return StallResponse(reverse=True, throttle_pwm=reverse_pwm,
                                 reason="stall detected; bounded reverse pulse")
        if self.stall_started_at is None:
            # The vessel is moving again, so a future stall gets a fresh pulse.
            self.reverse_attempts_used = 0
        return StallResponse()

    def _find_obstacle(self, detections, target_label: str | None, frame_shape):
        if target_label is None:
            return None
        height, width = frame_shape[:2]
        center = width / 2
        target_labels = {"bg", "br"} if target_label == "gate" else {target_label}
        candidates = []
        for item in detections:
            if (item.tracked or item.label in target_labels
                    or item.confidence < self.mission_config["obstacle_min_confidence"]):
                continue
            center_x = item.center_x
            centered = abs(center_x - center) / max(center, 1) <= self.mission_config["obstacle_center_fraction"]
            large = item.area / (width * height) >= self.mission_config["obstacle_area_ratio"]
            if centered and large:
                candidates.append(item)
        return max(candidates, key=lambda item: item.area, default=None)

    def check_obstacle(self, detections, target_label: str | None, frame_shape) -> str | None:
        obstacle = self._find_obstacle(detections, target_label, frame_shape)
        return f"large non-target obstacle in center ({obstacle.label})" if obstacle else None

    def avoid_obstacle(self, decision: MissionDecision, detections, frame_shape,
                       now: float) -> RecoveryAction | None:
        """Bounded lateral correction away from a large centered non-target buoy.

        A brief avoidance maneuver is attempted first. If the obstacle remains
        centered beyond ``obstacle_avoid_s`` the monitor escalates to SAFE_STOP
        because the correction direction can no longer be trusted.
        """
        if decision.state in (MissionState.DONE, MissionState.SAFE_STOP):
            return None
        obstacle = self._find_obstacle(detections, decision.target_label, frame_shape)
        if obstacle is None:
            self.obstacle_started_at = None
            return None
        if self.obstacle_started_at is None:
            self.obstacle_started_at = now
        if now - self.obstacle_started_at >= self.mission_config.get("obstacle_avoid_s", 2.0):
            return RecoveryAction(stop=True, level=5,
                                  reason=f"obstacle avoidance timed out ({obstacle.label})")
        height, width = frame_shape[:2]
        center = width / 2
        # Move the visual target to the side opposite the obstacle.
        side = -1.0 if obstacle.center_x >= center else 1.0
        fraction = self.mission_config.get("obstacle_avoid_fraction", 0.5)
        target_x = center + side * center * fraction
        return RecoveryAction(target_x=target_x, speed_hint=0.20, level=0,
                              reason=f"avoiding large non-target obstacle ({obstacle.label})")

    def recover(self, decision: MissionDecision, fresh_detections, telemetry: VehicleTelemetry,
                now: float, frame_width: int) -> RecoveryAction:
        expected = decision.target_label
        if decision.state in (MissionState.S2_PASS_BK, MissionState.S2_ARC_TO_BE, MissionState.SEARCH,
                              MissionState.S3_CONTACT_STOP, MissionState.DONE, MissionState.SAFE_STOP):
            self.last_visual_context = None
            self.target_wait_started_at = None
            self.last_visual_at = None
            self.last_visual_gps = None
            self.last_target_x = None
            self.last_heading = None
            return RecoveryAction(reason="recovery not required in this state")
        context = (decision.state, expected or "")
        if context != self.last_visual_context:
            self.last_visual_context = context
            self.target_wait_started_at = now
            self.last_visual_at = None
            self.last_visual_gps = None
            self.last_target_x = None
            self.last_heading = telemetry.heading_deg
        visible = decision.target_x is not None and any(
            not item.tracked
            and item.label in (("bg", "br") if expected == "gate" else (expected,))
            for item in fresh_detections
        ) if expected else False
        if visible:
            self.last_visual_at = now
            self.target_wait_started_at = None
            self.last_target_x = decision.target_x
            if telemetry.heading_deg is not None:
                self.last_heading = telemetry.heading_deg
            if self._gps_usable(telemetry):
                self.last_visual_gps = (telemetry.latitude, telemetry.longitude)
            return RecoveryAction(reason="visual target visible")
        if self.last_visual_at is None:
            wait_started = self.target_wait_started_at if self.target_wait_started_at is not None else now
            timeout = self.config.get("initial_target_timeout_s", 8.0)
            if now - wait_started >= timeout:
                return RecoveryAction(stop=True, level=5,
                                      reason=f"no visual target in {decision.state.value} for {timeout:.1f}s")
            return RecoveryAction(stop=True, reason="no initial visual target")

        lost_s = now - self.last_visual_at
        current_position = self.update_position(telemetry, now)
        center = frame_width / 2
        if lost_s <= self.config["coast_s"]:
            return RecoveryAction(self.last_target_x, 0.35, level=1, reason="level 1: brief coasting")
        if lost_s <= self.config["hold_s"]:
            if self.last_heading is not None and telemetry.heading_deg is not None:
                delta = (self.last_heading - telemetry.heading_deg + 180) % 360 - 180
                return RecoveryAction(center + max(-0.2, min(0.2, delta / 90)) * center,
                                      0.20, level=2, reason="level 2: heading hold")
            # Without compass data, hold the last visual bearing at low throttle
            # so the bounded sweep (level 3) can still take over.
            return RecoveryAction(self.last_target_x, 0.20, level=2,
                                  reason="level 2: heading unavailable, hold last visual bearing")
        if lost_s <= self.config["search_s"]:
            period = max(0.5, self.config["search_sweep_period_s"])
            phase = int((lost_s - self.config["hold_s"]) / period) % 2
            # Start the sweep on the side where the target was last visible.
            side = 1.0 if self.last_target_x is None or self.last_target_x >= center else -1.0
            offset = self.config["search_sweep_fraction"] * center * (1 if phase == 0 else -1) * side
            return RecoveryAction(center + offset, 0.15, level=3, reason="level 3: bounded visual sweep")
        return_target = self.last_visual_gps or self.home
        return_detail = "last visual fix" if self.last_visual_gps else "home"
        if (lost_s <= self.config["return_s"] and return_target
                and current_position is not None
                and telemetry.heading_deg is not None):
            desired = bearing_deg(*current_position, *return_target)
            delta = (desired - telemetry.heading_deg + 180) % 360 - 180
            return RecoveryAction(center + max(-0.25, min(0.25, delta / 90)) * center,
                                  0.15, level=4, reason=f"level 4: GPS/dead-reckoning return toward {return_detail}")
        return RecoveryAction(stop=True, level=5, reason="level 5: target lost beyond recovery window")
