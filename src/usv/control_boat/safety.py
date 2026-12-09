"""Pemeriksaan preflight, watchdog runtime, obstacle avoidance, dan recovery visual."""

from dataclasses import dataclass
import time

from usv.core.types import MissionDecision, MissionState, VehicleTelemetry


# Label buoy misi yang dihitung sebagai bukti visual kendaraan berada di lintasan.
BUOY_LABELS = frozenset({"be", "bg", "bk", "br"})


@dataclass(frozen=True)
class RecoveryAction:
    """Aksi terbatas yang diminta dari pengendali setelah target mulai hilang."""

    target_x: float | None = None
    speed_hint: float = 0.0
    stop: bool = False
    level: int = 0
    reason: str = ""


@dataclass(frozen=True)
class StallResponse:
    """Hasil pemeriksaan stall: lanjut, pulsa reverse, atau berhenti aman."""

    reverse: bool = False
    stop: bool = False
    throttle_pwm: int | None = None
    reason: str = ""


__all__ = ["RecoveryAction", "SafetyMonitor", "StallResponse"]


class SafetyMonitor:
    """Pantau telemetry dan persepsi untuk menolak kondisi operasi yang tidak aman."""

    def __init__(self, config: dict):
        """Ambil ambang keselamatan dari konfigurasi dan siapkan state watchdog."""
        self.config = config["safety"]
        self.mission_config = config["mission"]
        self.control = config.get("control", {})
        self.last_visual_at: float | None = None
        self.last_buoy_seen_at: float | None = None
        self.last_target_x: float | None = None
        self.last_heading: float | None = None
        self.last_visual_context: tuple[MissionState, str] | None = None
        self.target_wait_started_at: float | None = None
        self.stall_started_at: float | None = None
        self.reverse_started_at: float | None = None
        self.reverse_attempts_used = 0
        self.obstacle_started_at: float | None = None

    def check_buoy_visibility(self, fresh_detections, now: float) -> str | None:
        """Laporkan kegagalan jika tidak ada buoy baru selama batas waktu."""
        if any(not item.tracked and item.label in BUOY_LABELS for item in fresh_detections):
            self.last_buoy_seen_at = now
            return None
        if self.last_buoy_seen_at is None:
            self.last_buoy_seen_at = now
            return None
        timeout = float(self.config.get("no_buoy_timeout_s", 10.0))
        if now - self.last_buoy_seen_at >= timeout:
            return f"no buoy detections for {timeout:.1f}s"
        return None

    def check_preflight(self, telemetry: VehicleTelemetry) -> list[str]:
        """Kumpulkan semua alasan preflight gagal agar operator dapat memperbaikinya."""
        failures = []
        if not telemetry.heartbeat_ok:
            failures.append("MAVLink heartbeat unavailable")
        if self.config["require_battery_telemetry"] and telemetry.battery_remaining_pct is None:
            failures.append("battery telemetry required but unavailable")
        if (self.config["require_battery_telemetry"]
                and (telemetry.battery_age_s is None or telemetry.battery_age_s > self.config["telemetry_stale_s"])):
            failures.append("battery telemetry is stale")
        if (telemetry.battery_remaining_pct is not None
                and telemetry.battery_remaining_pct < self.config["minimum_battery_pct"]):
            failures.append("battery below configured minimum")
        return failures

    def check_runtime(self, telemetry: VehicleTelemetry, now: float | None = None) -> str | None:
        """Periksa takeover manual dan telemetry baterai selama misi berlangsung."""
        if telemetry.manual_override_active:
            return "operator manual override activated"
        if self.config["require_battery_telemetry"]:
            if (telemetry.battery_remaining_pct is None or telemetry.battery_age_s is None
                    or telemetry.battery_age_s > self.config["telemetry_stale_s"]):
                return "battery telemetry stale while required"
            if telemetry.battery_remaining_pct < self.config["minimum_battery_pct"]:
                return "battery below configured minimum"
        return None

    def check_stall(self, throttle_pwm: int, telemetry: VehicleTelemetry, now: float) -> str | None:
        """Deteksi stall hanya jika tersedia sensor yang dapat dipercaya.

        Speed MAVLink saja belum cukup untuk menyimpulkan stall pada kapal ini;
        jangan memicu pulsa reverse dari telemetry yang tidak memadai.
        """
        self.stall_started_at = None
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
        """Cari obstacle non-target yang besar dan berada di koridor tengah."""
        if target_label is None:
            return None
        height, width = frame_shape[:2]
        center = width / 2
        target_labels = {"bg", "br"} if target_label == "gate" else {target_label}
        candidates = []
        for item in detections:
            # Abaikan track lama, target misi, dan deteksi dengan confidence rendah.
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
        """Kembalikan alasan stop jika obstacle signifikan menghalangi koridor."""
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
        """Lakukan recovery bertahap saat target visual hilang.

        Urutannya: tunggu target awal atau lakukan sapuan terbatas, coast singkat,
        tahan heading, sapu area secara terbatas, lalu SAFE_STOP saat waktu habis.
        """
        expected = decision.target_label
        # State manuver atau terminal memiliki kendali khusus dan melewati recovery umum.
        if decision.state in (MissionState.S2_PASS_BK, MissionState.S2_ARC_TO_BE, MissionState.SEARCH,
                              MissionState.S3_CONTACT_STOP, MissionState.DONE, MissionState.SAFE_STOP):
            self.last_visual_context = None
            self.target_wait_started_at = None
            self.last_visual_at = None
            self.last_target_x = None
            self.last_heading = None
            return RecoveryAction(reason="recovery not required in this state")
        context = (decision.state, expected or "")
        # Mulai ulang timer ketika FSM berganti fase/target, bukan memakai timeout lama.
        if context != self.last_visual_context:
            self.last_visual_context = context
            self.target_wait_started_at = now
            self.last_visual_at = None
            self.last_target_x = None
            self.last_heading = telemetry.heading_deg
        expected_labels = {
            "gate": ("bg", "br"),
            "bk-pass-right": ("bk",),
        }.get(expected, (expected,) if expected else ())
        visible = decision.target_x is not None and any(
            not item.tracked
            and item.label in expected_labels
            for item in fresh_detections
        )
        center = frame_width / 2
        if visible:
            # Simpan posisi dan heading terakhir untuk dipakai jika deteksi berikutnya hilang.
            self.last_visual_at = now
            self.target_wait_started_at = None
            self.last_target_x = decision.target_x
            if telemetry.heading_deg is not None:
                self.last_heading = telemetry.heading_deg
            return RecoveryAction(reason="visual target visible")
        if self.last_visual_at is None:
            # Belum pernah melihat target fase ini: beri waktu terbatas, lalu berhenti.
            wait_started = self.target_wait_started_at if self.target_wait_started_at is not None else now
            timeout = self.config.get("initial_target_timeout_s", 8.0)
            if now - wait_started >= timeout:
                return RecoveryAction(stop=True, level=5,
                                      reason=f"no visual target in {decision.state.value} for {timeout:.1f}s")
            if decision.state == MissionState.S2_APPROACH_BK:
                period = max(0.5, self.config["search_sweep_period_s"])
                phase = int((now - wait_started) / period) % 2
                side = 1.0 if phase == 0 else -1.0
                offset = self.config["search_sweep_fraction"] * center * side
                return RecoveryAction(
                    center + offset, 0.15, level=3,
                    reason="bounded initial sweep while searching for bk",
                )
            return RecoveryAction(stop=True, reason="no initial visual target")

        lost_s = now - self.last_visual_at
        # Target baru hilang: pertahankan arah sementara, lalu tambah recovery bertahap.
        if lost_s <= self.config["coast_s"]:
            return RecoveryAction(self.last_target_x, 0.35, level=1, reason="level 1: brief coasting")
        if lost_s <= self.config["hold_s"]:
            if self.last_heading is not None and telemetry.heading_deg is not None:
                # Selisih heading dibungkus ke -180..180 agar selalu memakai
                # arah koreksi terpendek, termasuk saat melewati utara (0/360).
                delta = (self.last_heading - telemetry.heading_deg + 180) % 360 - 180
                # Normalisasi 90 derajat dan clamp bias supaya recovery tidak
                # memerintahkan belokan ekstrem saat kompas berubah tajam.
                return RecoveryAction(center + max(-0.2, min(0.2, delta / 90)) * center,
                                      0.20, level=2, reason="level 2: heading hold")
            # Without compass data, hold the last visual bearing at low throttle
            # so the bounded sweep (level 3) can still take over.
            return RecoveryAction(self.last_target_x, 0.20, level=2,
                                  reason="level 2: heading unavailable, hold last visual bearing")
        if lost_s <= self.config["search_s"]:
            period = max(0.5, self.config["search_sweep_period_s"])
            # Nomor fase berganti tiap period, menghasilkan sapuan kiri-kanan terbatas.
            phase = int((lost_s - self.config["hold_s"]) / period) % 2
            # Start the sweep on the side where the target was last visible.
            side = 1.0 if self.last_target_x is None or self.last_target_x >= center else -1.0
            # Mulai ke arah bearing target terakhir, kemudian balik arah di fase selanjutnya.
            offset = self.config["search_sweep_fraction"] * center * (1 if phase == 0 else -1) * side
            return RecoveryAction(center + offset, 0.15, level=3, reason="level 3: bounded visual sweep")
        return RecoveryAction(stop=True, level=5, reason="level 5: target lost beyond recovery window")
