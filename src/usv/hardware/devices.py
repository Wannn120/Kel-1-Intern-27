import threading
import time
from collections import deque

import cv2
from pymavlink import mavutil

from usv.hardware.ports import discover_mavlink_candidates
from usv.core.types import VehicleTelemetry


def frame_content_rect(frame_shape, width: int, height: int) -> tuple[int, int, int, int]:
    """Return the (x, y, width, height) bounds occupied by a fitted frame."""
    if width <= 0 or height <= 0:
        raise ValueError("frame width and height must be positive")
    source_height, source_width = frame_shape[:2]
    if source_width <= 0 or source_height <= 0:
        raise ValueError("source frame dimensions must be positive")
    scale = min(width / source_width, height / source_height)
    resized_width = max(1, round(source_width * scale))
    resized_height = max(1, round(source_height * scale))
    left = (width - resized_width) // 2
    top = (height - resized_height) // 2
    return left, top, resized_width, resized_height


def resize_frame(frame, width: int, height: int):
    """Fit a frame to processing dimensions without distorting its aspect ratio."""
    left, top, resized_width, resized_height = frame_content_rect(frame.shape, width, height)
    if frame.shape[1] == width and frame.shape[0] == height:
        return frame
    scale = min(width / frame.shape[1], height / frame.shape[0])
    interpolation = cv2.INTER_AREA if scale < 1 else cv2.INTER_LINEAR
    resized = cv2.resize(frame, (resized_width, resized_height), interpolation=interpolation)
    return cv2.copyMakeBorder(
        resized,
        top,
        height - resized_height - top,
        left,
        width - resized_width - left,
        cv2.BORDER_CONSTANT,
        value=(114, 114, 114),
    )


class TelemetryHistory:
    """Short timestamped telemetry buffer for frame/telemetry alignment."""

    def __init__(self, max_samples: int = 120, tolerance_s: float = 0.25):
        self._samples: deque[VehicleTelemetry] = deque(maxlen=max(2, int(max_samples)))
        self.tolerance_s = max(0.0, float(tolerance_s))

    def append(self, telemetry: VehicleTelemetry) -> None:
        self._samples.append(telemetry)

    def at(self, timestamp: float) -> VehicleTelemetry | None:
        """Return the sample closest to ``timestamp`` within the tolerance."""
        if not self._samples:
            return None
        best = min(self._samples, key=lambda sample: abs(sample.timestamp - timestamp))
        return best if abs(best.timestamp - timestamp) <= self.tolerance_s else None

    def clear(self) -> None:
        self._samples.clear()

    def __len__(self) -> int:
        return len(self._samples)



def wait_autopilot_heartbeat(connection, timeout: float):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        message = connection.recv_match(
            type="HEARTBEAT", blocking=True, timeout=max(0.01, deadline - time.monotonic())
        )
        if message is None:
            return None
        if (int(message.type) == mavutil.mavlink.MAV_TYPE_GCS
                or int(message.autopilot) == mavutil.mavlink.MAV_AUTOPILOT_INVALID):
            continue
        return message
    return None


def open_camera(index: int | str, width: int, height: int, fps: int,
                return_index: bool = False, exposure: float | None = None):
    candidates = range(10) if index == "auto" else [int(index)]
    for candidate in candidates:
        capture = cv2.VideoCapture(candidate)
        capture.set(cv2.CAP_PROP_FRAME_WIDTH, width)
        capture.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
        capture.set(cv2.CAP_PROP_FPS, fps)
        if exposure is not None:
            capture.set(cv2.CAP_PROP_EXPOSURE, float(exposure))
        ok, frame = capture.read()
        if ok and frame is not None:
            print(f"[camera] Aktif index {candidate}: {frame.shape[1]}x{frame.shape[0]}")
            return (capture, candidate) if return_index else capture
        capture.release()
    raise RuntimeError(f"Kamera tidak ditemukan pada index yang dicoba: {list(candidates)}")


class LatestFrameCamera:
    """Keep only the newest frame so inference never builds a stale queue."""

    def __init__(self, capture, reopen=None, reconnect_attempts: int = 3,
                 reconnect_delay_s: float = 0.5):
        self.capture = capture
        self.reopen = reopen
        self.reconnect_attempts = max(0, int(reconnect_attempts))
        self.reconnect_delay_s = max(0.0, float(reconnect_delay_s))
        self.condition = threading.Condition()
        self.frame = None
        self.frame_time = 0.0
        self.sequence = 0
        self.read_sequence = 0
        self.error: Exception | None = None
        self.stopped = False
        self.thread = threading.Thread(target=self._capture_loop, daemon=True)
        self.thread.start()

    def _try_reconnect(self) -> bool:
        if self.reopen is None or self.reconnect_attempts <= 0:
            return False
        for _ in range(self.reconnect_attempts):
            if self.stopped:
                return False
            try:
                self.capture.release()
            except Exception:
                pass
            if self.reconnect_delay_s:
                time.sleep(self.reconnect_delay_s)
            if self.stopped:
                return False
            try:
                replacement = self.reopen()
            except Exception:
                replacement = None
            if replacement is not None:
                self.capture = replacement
                print("[camera] Reconnected after frame failure")
                return True
        return False

    def _capture_loop(self) -> None:
        while not self.stopped:
            try:
                ok, frame = self.capture.read()
            except Exception:
                ok, frame = False, None
            if not ok or frame is None:
                if self._try_reconnect():
                    continue
                with self.condition:
                    self.error = RuntimeError("camera returned no frame and reconnect failed")
                    self.condition.notify_all()
                break
            with self.condition:
                self.frame = frame
                self.frame_time = time.monotonic()
                self.sequence += 1
                self.condition.notify_all()

    def read(self, timeout_s: float) -> tuple[bool, object | None, float]:
        with self.condition:
            available = self.condition.wait_for(
                lambda: self.sequence > self.read_sequence or self.stopped or self.error,
                timeout_s,
            )
            if not available or self.sequence <= self.read_sequence or self.error:
                return False, None, self.frame_time
            self.read_sequence = self.sequence
            return True, self.frame, self.frame_time

    def close(self) -> None:
        self.stopped = True
        self.capture.release()
        with self.condition:
            self.condition.notify_all()
        self.thread.join(timeout=1.0)


class VideoFileFrames:
    """Read video frames on the media clock, dropping frames when processing lags."""

    def __init__(self, capture, fallback_fps: float):
        self.capture = capture
        # Use the file's frame rate when available, otherwise the configured camera rate.
        self.fps = capture.get(cv2.CAP_PROP_FPS) or fallback_fps
        if self.fps <= 0:
            self.fps = fallback_fps
        self.frame_period = 1.0 / self.fps
        self.next_frame_at = time.monotonic()
        self.closed = False

    def restart(self) -> None:
        """Rewind the file and start its media clock after setup/preflight."""
        if not self.capture.set(cv2.CAP_PROP_POS_FRAMES, 0):
            raise RuntimeError("Unable to rewind the replay video before mission start")
        self.next_frame_at = time.monotonic()

    def read(self, timeout_s: float) -> tuple[bool, object | None, float]:
        """Return the next frame due on the media clock, skipping stale frames."""
        if self.closed:
            return False, None, time.monotonic()
        delay = self.next_frame_at - time.monotonic()
        if delay > 0:
            time.sleep(delay)
        # Advance the source when inference overruns so commands do not lag media time.
        late_frames = int((time.monotonic() - self.next_frame_at) / self.frame_period)
        for _ in range(late_frames):
            if not self.capture.grab():
                return False, None, self.next_frame_at
            self.next_frame_at += self.frame_period
        ok, frame = self.capture.read()
        # Age and telemetry synchronization use the actual delivery time, not
        # a media deadline that may be in the past after a decoder hiccup.
        frame_time = time.monotonic()
        self.next_frame_at += self.frame_period
        return ok, frame, frame_time

    def close(self) -> None:
        self.closed = True
        self.capture.release()


class MavlinkLink:
    def __init__(self, settings: dict):
        """Initialize MAVLink discovery from validated, centralized settings."""
        self._settings = settings
        self._candidates = discover_mavlink_candidates(
            settings["baud_rates"], settings["udp_endpoints"], settings["connection"],
            settings.get("tcp_endpoints", []),
        )
        self._auto_discovery = settings["connection"] == "auto"
        self._probe_timeout = settings["probe_timeout_s"]
        self._discovery_timeout = settings.get("discovery_timeout_s", 5.0)
        self._rate_hz: float | None = None
        self.connection = None
        self.last_heartbeat = 0.0
        self.heartbeat_timeout = settings["heartbeat_timeout_s"]
        self.steering_channel, self.throttle_channel = settings["steering_channel"], settings["throttle_channel"]
        self.autopilot_id = None
        self.vehicle_type_id = None
        self.custom_mode = None
        self.firmware_version = None
        self.rc_channels: tuple[int | None, ...] = ()
        self.servo_outputs: tuple[int | None, ...] = ()
        self.heading_deg = self.speed_mps = None
        self.battery_remaining_pct = None
        self.last_battery_update = 0.0
        self.operator_override_channel = settings.get("operator_override_channel")
        self.operator_override_pwm = settings.get("operator_override_pwm", 1800)
        self.manual_override_active = False
        self._telemetry_lock = threading.Lock()
        self._command_lock = threading.Lock()
        self._command: tuple[int, int] | None = None
        self._command_time = 0.0
        self._service_stop = threading.Event()
        self._service_thread: threading.Thread | None = None
        self._service_error: Exception | None = None
        self._neutral = (1500, 1500)
        self._command_timeout = 0.5
        # Once the operator takes over we release RC and stop overriding so the
        # transmitter regains full authority (plan section 9: prioritize manual).
        self._released = False
        self.history = TelemetryHistory(
            settings.get("telemetry_history_size", 120),
            settings.get("telemetry_sync_tolerance_s", 0.25),
        )
        if not self._open_connection():
            attempted = ", ".join(candidate.connection for candidate in self._candidates)
            raise ConnectionError(
                f"Heartbeat MAVLink tidak ditemukan pada kandidat: {attempted}. "
                "Jika memakai Mission Planner, pastikan Simulation > Start SITL sudah berjalan "
                "dan Mission Planner tetap terhubung (SITL Windows berhenti bila koneksi 5760 putus). "
                "Bila memakai Pixhawk, periksa kabel, driver, baud, dan port yang tidak dipakai aplikasi lain."
            )

    def _open_connection(self) -> bool:
        """Try candidates within one shared auto-discovery time budget."""
        deadline = (
            time.monotonic() + self._discovery_timeout
            if self._auto_discovery else None
        )
        for candidate_index, candidate in enumerate(self._candidates):
            remaining = deadline - time.monotonic() if deadline is not None else None
            if remaining is not None and remaining <= 0:
                break
            link = None
            try:
                print(f"[mavlink] Mencoba {candidate.connection} {candidate.baud or ''} {candidate.description}")
                # Let this loop own retries so serial, TCP, and UDP share one deadline.
                options = {"retries": 0} if self._auto_discovery else {}
                link = mavutil.mavlink_connection(
                    candidate.connection, baud=candidate.baud or 115200, **options
                )
                remaining = deadline - time.monotonic() if deadline is not None else None
                if remaining is not None and remaining <= 0:
                    link.close()
                    return False
                remaining_candidates = len(self._candidates) - candidate_index
                probe_timeout = (
                    min(self._probe_timeout, remaining / remaining_candidates)
                    if remaining is not None else self._probe_timeout
                )
                heartbeat = wait_autopilot_heartbeat(link, probe_timeout)
                if heartbeat is None:
                    link.close()
                    link = None
                    continue
                if deadline is not None and time.monotonic() >= deadline:
                    link.close()
                    return False
                self.connection = link
                self.last_heartbeat = time.monotonic()
                self.autopilot_id = int(heartbeat.autopilot)
                self.vehicle_type_id = int(heartbeat.type)
                self.custom_mode = int(heartbeat.custom_mode)
                link.target_system = heartbeat.get_srcSystem()
                link.target_component = heartbeat.get_srcComponent()
                self._service_error = None
                print(f"[mavlink] Heartbeat system={link.target_system} component={link.target_component}")
                return True
            except Exception as error:
                if link is not None:
                    try:
                        link.close()
                    except Exception as close_error:
                        print(f"[mavlink] Gagal menutup kandidat: {close_error}")
                print(f"[mavlink] Kandidat gagal: {error}")
        return False

    def reconnect(self) -> bool:
        """Close the dead link, send neutral, and rediscover a heartbeat.

        The main loop calls this once on heartbeat loss. If it succeeds the
        background command service is restarted; otherwise the caller must
        enter SAFE_STOP and let the autopilot failsafe take over.
        """
        if self._service_thread is not None:
            try:
                self._send_rc_now(*self._neutral)
            except Exception:
                pass
        self._stop_service()
        self.history.clear()
        if self.connection is not None:
            try:
                self.connection.close()
            except Exception:
                pass
            self.connection = None
        if not self._open_connection():
            return False
        if self._rate_hz is not None:
            self.start_background(self._rate_hz, self._command_timeout, *self._neutral)
        return True

    def poll_telemetry(self) -> VehicleTelemetry:
        if self._service_thread is None:
            self._read_messages()
        return self._telemetry_snapshot()

    def telemetry_at(self, timestamp: float) -> VehicleTelemetry | None:
        """Return the buffered telemetry snapshot nearest a frame timestamp."""
        with self._telemetry_lock:
            return self.history.at(timestamp)

    def _read_messages(self) -> None:
        if self.connection is None:
            return
        while True:
            message = self.connection.recv_match(blocking=False)
            if message is None:
                break
            kind = message.get_type()
            with self._telemetry_lock:
                if kind == "HEARTBEAT":
                    # Ignore Mission Planner/GCS heartbeats so a ground station
                    # cannot keep the vehicle heartbeat watchdog alive after the
                    # autopilot link is lost.
                    if (int(message.type) == mavutil.mavlink.MAV_TYPE_GCS
                            or int(message.autopilot) == mavutil.mavlink.MAV_AUTOPILOT_INVALID):
                        continue
                    self.last_heartbeat = time.monotonic()
                    self.autopilot_id = int(message.autopilot)
                    self.vehicle_type_id = int(message.type)
                    self.custom_mode = int(message.custom_mode)
                elif kind == "AUTOPILOT_VERSION":
                    version = int(message.flight_sw_version)
                    if version:
                        self.firmware_version = (
                            f"{(version >> 24) & 0xFF}.{(version >> 16) & 0xFF}."
                            f"{(version >> 8) & 0xFF}"
                        )
                elif kind == "GLOBAL_POSITION_INT":
                    if message.hdg != 65535:
                        self.heading_deg = message.hdg / 100.0
                elif kind == "VFR_HUD":
                    self.heading_deg = float(message.heading) % 360
                    self.speed_mps = float(message.groundspeed)
                elif kind == "SYS_STATUS" and message.battery_remaining >= 0:
                    self.battery_remaining_pct = int(message.battery_remaining)
                    self.last_battery_update = time.monotonic()
                elif kind == "RC_CHANNELS" and self.operator_override_channel is not None:
                    pwm = getattr(message, f"chan{self.operator_override_channel}_raw", 0)
                    self.manual_override_active = pwm >= self.operator_override_pwm
                if kind == "RC_CHANNELS":
                    self.rc_channels = tuple(
                        value if 800 <= value <= 2200 else None
                        for value in (int(getattr(message, f"chan{index}_raw", 0)) for index in range(1, 19))
                    )
                elif kind == "SERVO_OUTPUT_RAW":
                    self.servo_outputs = tuple(
                        value if 800 <= value <= 2200 else None
                        for value in (int(getattr(message, f"servo{index}_raw", 0)) for index in range(1, 17))
                    )

    def _telemetry_snapshot(self) -> VehicleTelemetry:
        now = time.monotonic()
        with self._telemetry_lock:
            snapshot = VehicleTelemetry(
                heartbeat_ok=(self._service_error is None and now - self.last_heartbeat <= self.heartbeat_timeout),
                heading_deg=self.heading_deg,
                speed_mps=self.speed_mps,
                battery_remaining_pct=self.battery_remaining_pct,
                battery_age_s=now - self.last_battery_update if self.last_battery_update else None,
                manual_override_active=self.manual_override_active,
                timestamp=now,
                autopilot_id=self.autopilot_id,
                vehicle_type_id=self.vehicle_type_id,
                custom_mode=self.custom_mode,
                firmware_version=self.firmware_version,
                rc_channels=self.rc_channels,
                servo_outputs=self.servo_outputs,
            )
            self.history.append(snapshot)
            return snapshot

    def collect_diagnostics(self, duration_s: float = 1.0) -> VehicleTelemetry:
        deadline = time.monotonic() + duration_s
        while time.monotonic() < deadline:
            self.poll_telemetry()
            time.sleep(0.05)
        return self._telemetry_snapshot()

    def read_parameter(self, name: str, timeout_s: float = 1.0,
                       attempts: int = 3) -> float:
        if not name or len(name) > 16:
            raise ValueError("MAVLink parameter name must contain 1 to 16 characters")
        if timeout_s <= 0 or attempts < 1:
            raise ValueError("parameter timeout and attempts must be positive")
        if self.connection is None:
            raise ConnectionError("MAVLink connection is not open")

        encoded_name = name.encode("ascii")
        for _ in range(attempts):
            self.connection.mav.param_request_read_send(
                self.connection.target_system,
                self.connection.target_component,
                encoded_name,
                -1,
            )
            deadline = time.monotonic() + timeout_s
            while time.monotonic() < deadline:
                message = self.connection.recv_match(
                    type="PARAM_VALUE",
                    blocking=True,
                    timeout=max(0.01, deadline - time.monotonic()),
                )
                if message is None:
                    break
                parameter_id = message.param_id
                if isinstance(parameter_id, bytes):
                    parameter_id = parameter_id.decode("ascii", errors="strict")
                if str(parameter_id).rstrip("\x00") == name:
                    return float(message.param_value)
        raise TimeoutError(f"Timed out reading MAVLink parameter {name}")

    def verify_sitl_boat_output_mapping(self) -> dict[str, float]:
        if (self.steering_channel, self.throttle_channel) != (1, 3):
            raise ValueError(
                "Twin-thruster SITL requires RC steering_channel=1 and throttle_channel=3"
            )
        expected = {
            "SERVO1_FUNCTION": 73.0,
            "SERVO3_FUNCTION": 74.0,
        }
        actual = {
            name: self.read_parameter(name)
            for name in expected
        }
        separate_steering = {
            "SERVO1_FUNCTION": 26.0,
            "SERVO3_FUNCTION": 70.0,
        }
        if actual not in (expected, separate_steering):
            details = ", ".join(f"{name}={value:g}" for name, value in actual.items())
            raise ValueError(
                "Unsupported SITL output mapping: " + details
                + ". Supported pairs are SERVO1_FUNCTION=26 / SERVO3_FUNCTION=70 "
                "(separate steering/throttle) or SERVO1_FUNCTION=73 / "
                "SERVO3_FUNCTION=74 (left/right differential throttle). "
                "No RC override has been sent."
            )
        return actual

    def _stop_service(self) -> None:
        if self._service_thread is not None:
            self._service_stop.set()
            self._service_thread.join(timeout=1.0)
            self._service_thread = None

    def start_background(self, rate_hz: float, command_timeout_s: float,
                         steering_center: int, throttle_stop: int) -> None:
        if self._service_thread is not None:
            return
        self._rate_hz = rate_hz
        self._neutral = (steering_center, throttle_stop)
        self._command_timeout = command_timeout_s
        self._service_stop.clear()
        self._service_thread = threading.Thread(target=self._service_loop, args=(rate_hz,), daemon=True)
        self._service_thread.start()

    def _service_loop(self, rate_hz: float) -> None:
        send_interval = 1.0 / max(rate_hz, 1.0)
        next_send = time.monotonic()
        try:
            while not self._service_stop.is_set():
                self._read_messages()
                now = time.monotonic()
                if now >= next_send:
                    with self._command_lock:
                        command, command_time = self._command, self._command_time
                    telemetry = self._telemetry_snapshot()
                    if command is None or now - command_time > self._command_timeout or not telemetry.heartbeat_ok:
                        self._send_rc_now(*self._neutral)
                    else:
                        self._send_rc_now(*command)
                    next_send = now + send_interval
                self._service_stop.wait(min(0.02, send_interval))
        except Exception as error:
            self._service_error = error
            self._service_stop.set()
            try:
                self._send_rc_now(*self._neutral)
            except Exception:
                pass

    def _send_rc_now(self, steering_pwm: int, throttle_pwm: int) -> None:
        if self.connection is None or self._released:
            return
        channels = [0] * 8
        channels[self.steering_channel - 1] = int(steering_pwm)
        channels[self.throttle_channel - 1] = int(throttle_pwm)
        self.connection.mav.rc_channels_override_send(
            self.connection.target_system, self.connection.target_component, *channels)

    def hand_over_control(self) -> None:
        """Stop overriding and release RC channels back to the pilot.

        Used when the operator flips the manual-takeover switch. The background
        command service is stopped so it cannot re-assert neutral, then all
        override channels are released (0 = let the transmitter drive them).
        """
        if self._released:
            return
        self._released = True
        self._stop_service()
        self.release_rc()

    def send_rc(self, steering_pwm: int, throttle_pwm: int) -> None:
        if self.connection is None or self._released:
            return
        if self._service_thread is not None:
            with self._command_lock:
                self._command = (int(steering_pwm), int(throttle_pwm))
                self._command_time = time.monotonic()
        else:
            self._send_rc_now(steering_pwm, throttle_pwm)

    def close(self) -> None:
        if self.connection:
            if self._service_thread is not None:
                self._stop_service()
                try:
                    self._send_rc_now(*self._neutral)
                    self.release_rc()
                except Exception:
                    pass
            try:
                self.connection.close()
            except Exception:
                pass
            self.connection = None

    def release_rc(self) -> None:
        if self.connection is None:
            return
        self.connection.mav.rc_channels_override_send(
            self.connection.target_system, self.connection.target_component, *([0] * 8))
