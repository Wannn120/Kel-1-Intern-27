"""Perangkat kamera dan tautan MAVLink untuk modul USV."""

import math
import threading
import time
from collections import deque

import cv2
from pymavlink import mavutil

from usv.hardware.ports import discover_mavlink_candidates
from usv.core.types import VehicleTelemetry


SITL_MOTORBOAT_PROFILE_PARAMETERS = {
    "FRAME_CLASS": 2.0,
    "RCMAP_ROLL": 1.0,
    "RCMAP_THROTTLE": 3.0,
    "SERVO1_FUNCTION": 26.0,
    "SERVO3_FUNCTION": 70.0,
    # RC1/RC3 memakai default Mission Planner/ArduRover (1100-1900); hanya dibaca, tidak diubah.
    "RC1_MIN": 1100.0,
    "RC1_TRIM": 1500.0,
    "RC1_MAX": 1900.0,
    "RC3_MIN": 1100.0,
    "RC3_TRIM": 1500.0,
    "RC3_MAX": 1900.0,
    "SERVO1_MIN": 1000.0,
    "SERVO1_TRIM": 1500.0,
    "SERVO1_MAX": 2000.0,
    "SERVO3_MIN": 1000.0,
    "SERVO3_TRIM": 1500.0,
    "SERVO3_MAX": 2000.0,
    # Lingkungan simulasi dibiarkan default SITL (angin/arus/gelombang mati).
    "SIM_TIDE_SPEED": 0.0,
    "SIM_WIND_SPD": 0.0,
    "SIM_WIND_T": 1.0,
    "SIM_WAVE_ENABLE": 0.0,
}


def sampled_frame_index(sample_index: int, source_fps: float, sample_rate_hz: float) -> int:
    """Return the deterministic source-frame index for one fixed-rate sample."""
    if sample_index < 0:
        raise ValueError("sample index must not be negative")
    if source_fps <= 0 or sample_rate_hz <= 0:
        raise ValueError("source FPS and sample rate must be positive")
    return round(sample_index * source_fps / sample_rate_hz)


def effective_sample_rate(source_fps: float, requested_rate_hz: float) -> float:
    """Cap a replay sampling rate at the source FPS to avoid repeated frames."""
    if source_fps <= 0 or requested_rate_hz <= 0:
        raise ValueError("source FPS and requested sample rate must be positive")
    return min(source_fps, requested_rate_hz)


def video_source_fps(capture, fallback_fps: float) -> float:
    """Return a finite positive video FPS, falling back when metadata is invalid."""
    try:
        fps = float(capture.get(cv2.CAP_PROP_FPS))
    except (TypeError, ValueError):
        return float(fallback_fps)
    return fps if math.isfinite(fps) and fps > 0 else float(fallback_fps)


def frame_content_rect(frame_shape, width: int, height: int) -> tuple[int, int, int, int]:
    """Hitung batas (x, y, lebar, tinggi) bingkai yang dipasangkan dengan proporsi."""
    if width <= 0 or height <= 0:
        raise ValueError("frame width and height must be positive")
    source_height, source_width = frame_shape[:2]
    if source_width <= 0 or source_height <= 0:
        raise ValueError("source frame dimensions must be positive")
    # Satu skala untuk kedua sumbu menjaga rasio; sisa ruang dibagi rata sebagai letterbox.
    scale = min(width / source_width, height / source_height)
    resized_width = max(1, round(source_width * scale))
    resized_height = max(1, round(source_height * scale))
    left = (width - resized_width) // 2
    top = (height - resized_height) // 2
    return left, top, resized_width, resized_height


def resize_frame(frame, width: int, height: int):
    """Sesuaikan bingkai ke ukuran pemrosesan tanpa mengubah rasio aspek."""
    left, top, resized_width, resized_height = frame_content_rect(frame.shape, width, height)
    if frame.shape[1] == width and frame.shape[0] == height:
        return frame
    # AREA cocok untuk mengecilkan gambar, sedangkan LINEAR menjaga hasil pembesaran tetap halus.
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
    """Buffer telemetri bertanda waktu untuk menyelaraskan bingkai dengan data."""

    def __init__(self, max_samples: int = 120, tolerance_s: float = 0.25):
        """Atur kapasitas sampel dan toleransi pencarian waktu dalam detik."""
        # Minimal dua sampel berguna untuk penyesuaian ukuran, toleransi negatif tidak bermakna.
        self._samples: deque[VehicleTelemetry] = deque(maxlen=max(2, int(max_samples)))
        self.tolerance_s = max(0.0, float(tolerance_s))

    def append(self, telemetry: VehicleTelemetry) -> None:
        """Tambahkan satu snapshot telemetri terbaru."""
        self._samples.append(telemetry)

    def at(self, timestamp: float) -> VehicleTelemetry | None:
        """Cari sampel terdekat dengan timestamp jika masih dalam toleransi."""
        if not self._samples:
            return None
        best = min(self._samples, key=lambda sample: abs(sample.timestamp - timestamp))
        return best if abs(best.timestamp - timestamp) <= self.tolerance_s else None

    def clear(self) -> None:
        """Kosongkan seluruh riwayat telemetri."""
        self._samples.clear()

    def __len__(self) -> int:
        """Berikan jumlah sampel telemetri yang tersimpan."""
        return len(self._samples)



def wait_autopilot_heartbeat(connection, timeout: float):
    """Tunggu heartbeat autopilot, abaikan pesan heartbeat dari stasiun darat."""
    # Gunakan clock monotonik agar timeout tidak terpengaruh perubahan jam sistem.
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
    """Buka kamera index tertentu atau coba index 0–9 saat index adalah ``auto``."""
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
    """Simpan hanya bingkai terbaru agar inferensi tidak mengantre bingkai lama."""

    def __init__(self, capture, reopen=None, reconnect_attempts: int = 3,
                 reconnect_delay_s: float = 0.5):
        """Jalankan pembaca latar; koneksi dapat dibuka ulang bila tersedia fungsi reopen."""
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
        """Tutup dan buka kembali kamera sesuai jumlah percobaan yang diizinkan."""
        if self.reopen is None or self.reconnect_attempts <= 0:
            return False
        # Hentikan capture yang gagal, jeda antar percobaan, lalu minta handle baru.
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
        """Baca kamera terus-menerus dan beritahukan pembaca saat frame berganti."""
        while not self.stopped:
            try:
                ok, frame = self.capture.read()
            except Exception:
                ok, frame = False, None
            if not ok or frame is None:
                # Tanpa pemulihan, bangunkan pembaca dengan error agar tidak menunggu tanpa batas.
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
        """Ambil frame baru dalam batas timeout; waktu dibaca dari clock proses."""
        with self.condition:
            # Sequence memastikan pemanggil hanya menerima frame yang lebih baru dari bacaan sebelumnya.
            available = self.condition.wait_for(
                lambda: self.sequence > self.read_sequence or self.stopped or self.error,
                timeout_s,
            )
            if not available or self.sequence <= self.read_sequence or self.error:
                return False, None, self.frame_time
            self.read_sequence = self.sequence
            return True, self.frame, self.frame_time

    def close(self) -> None:
        """Hentikan thread pembaca dan lepaskan perangkat kamera."""
        self.stopped = True
        self.capture.release()
        with self.condition:
            self.condition.notify_all()
        self.thread.join(timeout=1.0)


class VideoFileFrames:
    """Baca video menurut clock media, dengan opsi sampling tetap untuk SITL."""

    def __init__(self, capture, fallback_fps: float, sample_rate_hz: float | None = None):
        """Gunakan FPS video bila ada, atau fallback_fps untuk perhitungan interval."""
        self.capture = capture
        self.fps = video_source_fps(capture, fallback_fps)
        if sample_rate_hz is not None and sample_rate_hz <= 0:
            raise ValueError("Video sample rate must be positive")
        # Pemutaran SITL memilih indeks frame berdasarkan laju tetap, bukan keterlambatan CPU.
        self.sample_rate_hz = (
            effective_sample_rate(self.fps, sample_rate_hz)
            if sample_rate_hz else None
        )
        # Deadline frame berbasis waktu monotonic agar laju replay tidak bergantung jam dinding.
        self.frame_period = 1.0 / (self.sample_rate_hz or self.fps)
        self.next_frame_at = time.monotonic()
        self._frame_index = 0
        self._sample_index = 0
        self._media_time_s = 0.0
        self.closed = False

    def restart(self) -> None:
        """Kembalikan video ke awal dan mulai ulang clock media setelah preflight."""
        if not self.capture.set(cv2.CAP_PROP_POS_FRAMES, 0):
            raise RuntimeError("Unable to rewind the replay video before mission start")
        self.next_frame_at = time.monotonic()
        self._frame_index = 0
        self._sample_index = 0
        self._media_time_s = 0.0

    @property
    def media_time_s(self) -> float:
        """Media timestamp of the most recently delivered frame."""
        return self._media_time_s

    def read(self, timeout_s: float) -> tuple[bool, object | None, float]:
        """Kembalikan frame sesuai clock media, atau indeks sampel tetap bila dikonfigurasi."""
        if self.closed:
            return False, None, time.monotonic()
        delay = self.next_frame_at - time.monotonic()
        if delay > 0:
            time.sleep(delay)
        if self.sample_rate_hz is not None:
            target_index = sampled_frame_index(
                self._sample_index, self.fps, self.sample_rate_hz)
            for _ in range(max(0, target_index - self._frame_index)):
                if not self.capture.grab():
                    return False, None, self.next_frame_at
                self._frame_index += 1
        else:
            # Mode replay biasa melewatkan frame basi agar clock media tidak tertinggal.
            late_frames = int((time.monotonic() - self.next_frame_at) / self.frame_period)
            for _ in range(late_frames):
                if not self.capture.grab():
                    return False, None, self.next_frame_at
                self.next_frame_at += self.frame_period
        ok, frame = self.capture.read()
        # Age and telemetry synchronization use the actual delivery time, not
        # a media deadline that may be in the past after a decoder hiccup.
        frame_time = time.monotonic()
        if ok:
            self._media_time_s = max(0, self._frame_index) / self.fps
            self._frame_index += 1
            self._sample_index += 1
        self.next_frame_at += self.frame_period
        return ok, frame, frame_time

    def close(self) -> None:
        """Tandai replay ditutup dan lepaskan objek capture video."""
        self.closed = True
        self.capture.release()


class MavlinkLink:
    """Kelola koneksi MAVLink, telemetry, dan pengiriman RC override ke autopilot."""

    def __init__(self, settings: dict):
        """Inisialisasi kandidat koneksi dan parameter kendali dari settings terpusat."""
        self._settings = settings
        self._candidates = discover_mavlink_candidates(
            settings["baud_rates"], settings["udp_endpoints"], settings["connection"],
            settings.get("tcp_endpoints", []),
        )
        self._auto_discovery = settings["connection"] == "auto"
        # Batas probe per kandidat dibagi dari budget discovery keseluruhan saat mode otomatis.
        self._probe_timeout = settings["probe_timeout_s"]
        self._discovery_timeout = settings.get("discovery_timeout_s", 5.0)
        self._rate_hz: float | None = None
        self.connection = None
        self.last_heartbeat = 0.0
        # Watchdog heartbeat memicu status tidak sehat dan pengiriman RC netral.
        self.heartbeat_timeout = settings["heartbeat_timeout_s"]
        # Nomor kanal konfigurasi memakai indeks MAVLink 1-based.
        self.steering_channel, self.throttle_channel = settings["steering_channel"], settings["throttle_channel"]
        self.autopilot_id = None
        self.vehicle_type_id = None
        self.custom_mode = None
        self.armed: bool | None = None
        self._last_command_ack: tuple[int, int, float] | None = None
        self.firmware_version = None
        self.rc_channels: tuple[int | None, ...] = ()
        self.servo_outputs: tuple[int | None, ...] = ()
        self.heading_deg = self.speed_mps = None
        self.battery_remaining_pct = None
        self.last_battery_update = 0.0
        self.operator_override_channel = settings.get("operator_override_channel")
        # PWM pada/di atas ambang ini menandakan operator mengambil alih kendali.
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
        # Deadline bersama mencegah banyak endpoint memperpanjang pencarian tanpa batas.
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
                # Alokasikan sisa waktu merata agar kandidat terakhir tetap sempat diuji.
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
                base_mode = getattr(heartbeat, "base_mode", None)
                if base_mode is not None:
                    self.armed = bool(
                        int(base_mode) & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED
                    )
                link.target_system = heartbeat.get_srcSystem()
                link.target_component = heartbeat.get_srcComponent()
                self._service_error = None
                print(f"[mavlink] Heartbeat system={link.target_system} component={link.target_component}")
                self._request_rc_stream()
                return True
            except Exception as error:
                if link is not None:
                    try:
                        link.close()
                    except Exception as close_error:
                        print(f"[mavlink] Gagal menutup kandidat: {close_error}")
                print(f"[mavlink] Kandidat gagal: {error}")
        return False

    def _request_rc_stream(self, rate_hz: float = 20.0) -> None:
        """Minta autopilot menyiarkan RC_CHANNELS agar switch takeover terbaca cepat.

        Hanya dilakukan bila kanal takeover dikonfigurasi. Best-effort: kegagalan
        tidak membatalkan koneksi karena autopilot mungkin sudah menyiarkannya.
        """
        if getattr(self, "operator_override_channel", None) is None or self.connection is None:
            return
        try:
            self.connection.mav.command_long_send(
                self.connection.target_system, self.connection.target_component,
                mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, 0,
                float(mavutil.mavlink.MAVLINK_MSG_ID_RC_CHANNELS),
                1_000_000.0 / rate_hz, 0, 0, 0, 0, 0,
            )
        except Exception as error:
            print(f"[mavlink] Gagal meminta stream RC_CHANNELS: {error}")

    def reconnect(self) -> bool:
        """Close the dead link, send neutral, and rediscover a heartbeat.

        The main loop calls this once on heartbeat loss. If it succeeds the
        background command service is restarted; otherwise the caller must
        enter SAFE_STOP and let the autopilot failsafe take over.
        """
        if self._service_thread is not None:
            try:
                # Kirim netral sebelum menutup tautan yang hilang bila layanan masih berjalan.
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
        """Baca pesan antrean apabila layanan latar belum aktif lalu buat snapshot."""
        # Thread layanan yang sudah berhenti (misalnya setelah takeover) tidak lagi
        # membaca pesan, jadi pembacaan dikembalikan ke pemanggil.
        if self._service_thread is None or not self._service_thread.is_alive():
            self._read_messages()
        return self._telemetry_snapshot()

    def telemetry_at(self, timestamp: float) -> VehicleTelemetry | None:
        """Return the buffered telemetry snapshot nearest a frame timestamp."""
        with self._telemetry_lock:
            return self.history.at(timestamp)

    def _read_messages(self) -> None:
        """Sinkronkan pesan heartbeat, posisi, baterai, RC, dan servo ke state telemetri."""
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
                    self.armed = bool(
                        int(message.base_mode)
                        & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED
                    )
                elif kind == "COMMAND_ACK":
                    self._last_command_ack = (
                        int(message.command),
                        int(message.result),
                        time.monotonic(),
                    )
                elif kind == "AUTOPILOT_VERSION":
                    version = int(message.flight_sw_version)
                    if version:
                        # Versi MAVLink tersimpan sebagai tiga byte mayor/minor/patch teratas.
                        self.firmware_version = (
                            f"{(version >> 24) & 0xFF}.{(version >> 16) & 0xFF}."
                            f"{(version >> 8) & 0xFF}"
                        )
                elif kind == "GLOBAL_POSITION_INT":
                    if message.hdg != 65535:
                        # Heading GLOBAL_POSITION_INT memakai satuan centidegree; 65535 berarti invalid.
                        self.heading_deg = message.hdg / 100.0
                elif kind == "VFR_HUD":
                    self.heading_deg = float(message.heading) % 360
                    self.speed_mps = float(message.groundspeed)
                elif kind == "SYS_STATUS" and message.battery_remaining >= 0:
                    self.battery_remaining_pct = int(message.battery_remaining)
                    self.last_battery_update = time.monotonic()
                elif kind == "RC_CHANNELS" and self.operator_override_channel is not None:
                    pwm = int(getattr(message, f"chan{self.operator_override_channel}_raw", 0))
                    # 0 atau UINT16_MAX berarti kanal tidak tersedia; itu bukan switch takeover.
                    self.manual_override_active = (
                        800 <= pwm <= 2200 and pwm >= self.operator_override_pwm
                    )
                if kind == "RC_CHANNELS":
                    # Nilai di luar rentang PWM lazim dianggap belum tersedia, bukan telemetri valid.
                    self.rc_channels = tuple(
                        value if 800 <= value <= 2200 else None
                        for value in (int(getattr(message, f"chan{index}_raw", 0)) for index in range(1, 19))
                    )
                elif kind == "SERVO_OUTPUT_RAW":
                    # Simpan kanal servo keluaran terpisah dari kanal RC masukan.
                    self.servo_outputs = tuple(
                        value if 800 <= value <= 2200 else None
                        for value in (int(getattr(message, f"servo{index}_raw", 0)) for index in range(1, 17))
                    )

    def _telemetry_snapshot(self) -> VehicleTelemetry:
        """Ambil satu snapshot telemetri terkunci dan masukkan ke riwayat sinkronisasi."""
        now = time.monotonic()
        with self._telemetry_lock:
            snapshot = VehicleTelemetry(
                heartbeat_ok=(self._service_error is None and now - self.last_heartbeat <= self.heartbeat_timeout),
                armed=self.armed,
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

    def set_armed(self, armed: bool, timeout_s: float) -> None:
        """Kirim ARM/DISARM tanpa force flag dan tunggu ACK serta heartbeat konfirmasi."""
        if timeout_s <= 0:
            raise ValueError("ARM/DISARM timeout must be positive")
        if self.connection is None:
            raise ConnectionError("MAVLink connection is not open")

        telemetry = self.poll_telemetry()
        if not telemetry.heartbeat_ok:
            raise ConnectionError("Cannot change armed state without a live autopilot heartbeat")
        if telemetry.armed is None:
            raise RuntimeError("Autopilot heartbeat does not report armed state")
        if telemetry.manual_override_active:
            self.hand_over_control()
            raise RuntimeError("Operator manual override is active")
        if telemetry.armed == armed:
            return

        command = mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM
        with self._telemetry_lock:
            self._last_command_ack = None
        self.connection.mav.command_long_send(
            self.connection.target_system,
            self.connection.target_component,
            command,
            0,
            1.0 if armed else 0.0,
            0.0,
            0.0,
            0.0,
            0.0,
            0.0,
            0.0,
        )

        accepted = mavutil.mavlink.MAV_RESULT_ACCEPTED
        in_progress = mavutil.mavlink.MAV_RESULT_IN_PROGRESS
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            if self._service_thread is None:
                self._read_messages()
            telemetry = self._telemetry_snapshot()
            with self._telemetry_lock:
                ack = self._last_command_ack
            if telemetry.manual_override_active:
                self.hand_over_control()
                raise RuntimeError("Operator manual override activated during ARM/DISARM")
            if ack is not None and ack[0] == command:
                if ack[1] not in (accepted, in_progress):
                    raise RuntimeError(
                        f"Autopilot rejected {'ARM' if armed else 'DISARM'} "
                        f"command (MAV_RESULT={ack[1]})"
                    )
                if ack[1] == accepted and telemetry.heartbeat_ok and telemetry.armed == armed:
                    return
            if not telemetry.heartbeat_ok:
                raise ConnectionError(
                    f"MAVLink heartbeat lost while waiting for "
                    f"{'ARM' if armed else 'DISARM'} confirmation"
                )
            time.sleep(0.05)
        raise TimeoutError(
            f"Autopilot did not confirm {'ARM' if armed else 'DISARM'} "
            f"within {timeout_s:.1f}s"
        )

    def collect_diagnostics(self, duration_s: float = 1.0) -> VehicleTelemetry:
        """Kumpulkan telemetri selama durasi dan kembalikan snapshot terakhir."""
        deadline = time.monotonic() + duration_s
        while time.monotonic() < deadline:
            self.poll_telemetry()
            time.sleep(0.05)
        return self._telemetry_snapshot()

    def read_parameter(self, name: str, timeout_s: float = 1.0,
                       attempts: int = 3) -> float:
        """Baca parameter MAVLink 1–16 karakter dengan batas waktu dan jumlah percobaan."""
        if not name or len(name) > 16:
            raise ValueError("MAVLink parameter name must contain 1 to 16 characters")
        if timeout_s <= 0 or attempts < 1:
            raise ValueError("parameter timeout and attempts must be positive")
        if self.connection is None:
            raise ConnectionError("MAVLink connection is not open")

        encoded_name = name.encode("ascii")
        # Setiap percobaan memiliki timeout sendiri; abaikan balasan parameter lain.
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

    def verify_sitl_boat_profile(self) -> dict[str, float]:
        """Validate the canonical ArduPilot motorboat steering/throttle profile."""
        if (self.steering_channel, self.throttle_channel) != (1, 3):
            raise ValueError(
                "Motorboat SITL requires RC steering_channel=1 and throttle_channel=3"
            )
        actual = {
            name: self.read_parameter(name, timeout_s=0.8, attempts=1)
            for name in SITL_MOTORBOAT_PROFILE_PARAMETERS
        }
        mismatches = {
            name: (value, SITL_MOTORBOAT_PROFILE_PARAMETERS[name])
            for name, value in actual.items()
            if abs(value - SITL_MOTORBOAT_PROFILE_PARAMETERS[name]) > 1e-3
        }
        if mismatches:
            details = ", ".join(
                f"{name}={actual_value:g} (expected {expected_value:g})"
                for name, (actual_value, expected_value) in mismatches.items()
            )
            raise ValueError(
                "SITL profile mismatch: " + details
                + ". Use the ArduRover motorboat steering/throttle defaults with the same "
                "RC/output calibration and simulation environment. "
                "No RC override has been sent."
            )
        return actual

    @staticmethod
    def _scale_pwm(value: int | float, source_min: int, source_max: int,
                   target_min: int, target_max: int) -> int:
        """Scale a configured PWM value proportionally into autopilot RC calibration."""
        fraction = (float(value) - source_min) / (source_max - source_min)
        return round(target_min + fraction * (target_max - target_min))

    def auto_configure_live_boat(
        self, config: dict,
    ) -> dict[str, int | list[int]]:
        """Read ArduPilot mapping/calibration and adapt the in-memory live profile.

        This only reads autopilot parameters. It cannot verify wiring or propeller
        direction, so the existing operator-ready prompt remains mandatory.
        """
        if self.autopilot_id != 3 or self.vehicle_type_id not in (10, 11):
            raise ValueError(
                "Automatic live mapping supports only ArduPilot Rover/Boat; "
                "no RC override has been sent"
            )

        steering_mapping = self.read_parameter("RCMAP_ROLL", 0.5, 1)
        throttle_mapping = self.read_parameter("RCMAP_THROTTLE", 0.5, 1)
        steering_channel = round(steering_mapping)
        throttle_channel = round(throttle_mapping)
        if (abs(steering_mapping - steering_channel) > 1e-3
                or abs(throttle_mapping - throttle_channel) > 1e-3):
            raise ValueError(
                "Autopilot RC channel mapping is not an integer; "
                "no RC override has been sent"
            )
        if not (1 <= steering_channel <= 8 and 1 <= throttle_channel <= 8):
            raise ValueError(
                "Autopilot RC mapping is outside MAVLink override channels 1-8; "
                "no RC override has been sent"
            )
        if steering_channel == throttle_channel:
            raise ValueError(
                "Autopilot maps steering and throttle to the same RC channel; "
                "no RC override has been sent"
            )
        override_channel = config["mavlink"].get("operator_override_channel")
        if override_channel in (steering_channel, throttle_channel):
            raise ValueError(
                "Detected actuator mapping conflicts with operator_override_channel; "
                "no RC override has been sent"
            )

        functions: dict[int, list[int]] = {26: [], 70: []}
        for output_channel in range(1, 17):
            function_value = self.read_parameter(
                f"SERVO{output_channel}_FUNCTION", 0.5, 1,
            )
            function = round(function_value)
            if abs(function_value - function) > 1e-3:
                raise ValueError(
                    f"SERVO{output_channel}_FUNCTION is not an integer; "
                    "no RC override has been sent"
                )
            if function in functions:
                functions[function].append(output_channel)
        if not functions[26] or not functions[70]:
            raise ValueError(
                "Could not detect ArduPilot outputs for steering "
                f"(SERVOx_FUNCTION=26: {functions[26]}) and throttle "
                f"(SERVOx_FUNCTION=70: {functions[70]}); no RC override has been sent"
            )

        def read_calibration(prefix: str, channel: int) -> tuple[int, int, int]:
            values = tuple(round(self.read_parameter(
                f"{prefix}{channel}_{suffix}", 0.5, 1,
            )) for suffix in ("MIN", "TRIM", "MAX"))
            minimum, trim, maximum = values
            if not (500 <= minimum < trim < maximum <= 2500):
                raise ValueError(
                    f"Invalid {prefix}{channel} MIN/TRIM/MAX calibration "
                    f"{values}; no RC override has been sent"
                )
            return values

        steering_rc = read_calibration("RC", steering_channel)
        throttle_rc = read_calibration("RC", throttle_channel)
        steering_outputs = {
            channel: read_calibration("SERVO", channel)
            for channel in functions[26]
        }
        throttle_outputs = {
            channel: read_calibration("SERVO", channel)
            for channel in functions[70]
        }

        mavlink = config["mavlink"]
        mavlink["steering_channel"] = steering_channel
        mavlink["throttle_channel"] = throttle_channel
        self.steering_channel, self.throttle_channel = (
            steering_channel, throttle_channel,
        )
        control = config["control"]
        control["steering_pwm_min"] = self._scale_pwm(
            control["steering_pwm_min"], 1000, 2000,
            steering_rc[0], steering_rc[2],
        )
        control["steering_pwm_max"] = self._scale_pwm(
            control["steering_pwm_max"], 1000, 2000,
            steering_rc[0], steering_rc[2],
        )
        control["steering_pwm_center"] = steering_rc[1]
        if not control["steering_pwm_min"] < steering_rc[1] < control["steering_pwm_max"]:
            raise ValueError(
                "Detected steering trim falls outside the configured steering "
                "range; no RC override has been sent"
            )
        control["steering_pwm_per_error"] = round(
            control["steering_pwm_per_error"]
            * (steering_rc[2] - steering_rc[0]) / 1000
        )
        control["throttle_pwm_stop"] = throttle_rc[1]
        control["throttle_pwm_min"] = max(
            throttle_rc[1],
            self._scale_pwm(control["throttle_pwm_min"], 1000, 2000,
                            throttle_rc[0], throttle_rc[2]),
        )
        control["throttle_pwm_max"] = self._scale_pwm(
            control["throttle_pwm_max"], 1000, 2000,
            throttle_rc[0], throttle_rc[2],
        )
        if control["throttle_pwm_max"] < control["throttle_pwm_min"]:
            raise ValueError(
                "Detected throttle range cannot support the configured forward "
                "throttle envelope; no RC override has been sent"
            )

        speed = config["speed"]
        for key in ("minimum_pwm", "maximum_pwm", "black_pass_pwm", "arc_pwm",
                    "finish_approach_pwm", "finish_push_pwm"):
            speed[key] = self._scale_pwm(
                speed[key], 1000, 2000, throttle_rc[0], throttle_rc[2],
            )
        speed["minimum_pwm"] = max(
            control["throttle_pwm_min"], throttle_rc[1], speed["minimum_pwm"],
        )
        speed["maximum_pwm"] = min(
            control["throttle_pwm_max"], speed["maximum_pwm"],
        )
        if speed["minimum_pwm"] > speed["maximum_pwm"]:
            raise ValueError(
                "Detected throttle calibration cannot support the configured "
                "speed profile; no RC override has been sent"
            )
        for key in ("black_pass_pwm", "arc_pwm", "finish_approach_pwm",
                    "finish_push_pwm"):
            speed[key] = max(speed["minimum_pwm"], min(speed["maximum_pwm"], speed[key]))

        if control.get("reverse_enabled", False):
            control["reverse_pwm"] = self._scale_pwm(
                control["reverse_pwm"], 1000, 2000,
                throttle_rc[0], throttle_rc[2],
            )
            if not throttle_rc[0] <= control["reverse_pwm"] < throttle_rc[1]:
                raise ValueError(
                    "Configured reverse PWM does not map below detected throttle "
                    "trim; no RC override has been sent"
                )
        return {
            "steering_rc_channel": steering_channel,
            "throttle_rc_channel": throttle_channel,
            "steering_servo_outputs": functions[26],
            "throttle_servo_outputs": functions[70],
            "steering_rc_min": steering_rc[0],
            "steering_rc_trim": steering_rc[1],
            "steering_rc_max": steering_rc[2],
            "throttle_rc_min": throttle_rc[0],
            "throttle_rc_trim": throttle_rc[1],
            "throttle_rc_max": throttle_rc[2],
            **{
                f"steering_servo{channel}_{name}": value
                for channel, calibration in steering_outputs.items()
                for name, value in zip(("min", "trim", "max"), calibration)
            },
            **{
                f"throttle_servo{channel}_{name}": value
                for channel, calibration in throttle_outputs.items()
                for name, value in zip(("min", "trim", "max"), calibration)
            },
        }

    def _stop_service(self) -> None:
        """Minta thread pengirim RC berhenti dan tunggu hingga selesai."""
        if self._service_thread is not None:
            self._service_stop.set()
            self._service_thread.join(timeout=1.0)
            self._service_thread = None

    def start_background(self, rate_hz: float, command_timeout_s: float,
                         steering_center: int, throttle_stop: int) -> None:
        """Mulai pengirim RC berkala; PWM tengah dan stop menjadi nilai aman."""
        if self._service_thread is not None:
            return
        self._rate_hz = rate_hz
        # Kondisi ini dipakai jika perintah basi, heartbeat hilang, atau thread gagal.
        self._neutral = (steering_center, throttle_stop)
        self._command_timeout = command_timeout_s
        self._service_stop.clear()
        self._service_thread = threading.Thread(target=self._service_loop, args=(rate_hz,), daemon=True)
        self._service_thread.start()

    def _service_loop(self, rate_hz: float) -> None:
        """Kirim perintah terbaru pada interval; kirim neutral saat kedaluwarsa atau tidak sehat."""
        # Jangan membagi dengan nol/angka negatif; interval selanjutnya mengikuti rate efektif.
        send_interval = 1.0 / max(rate_hz, 1.0)
        next_send = time.monotonic()
        try:
            while not self._service_stop.is_set():
                self._read_messages()
                if self.manual_override_active and not self._released:
                    # Switch takeover terbaca: lepas RC saat itu juga tanpa menunggu loop
                    # utama (yang bisa tertahan inferensi/kamera) agar pilot langsung
                    # memegang kemudi dan throttle.
                    self._released = True
                    self.release_rc()
                    print("[safety] Switch takeover terdeteksi; RC dilepas ke pilot")
                    break
                now = time.monotonic()
                if now >= next_send:
                    with self._command_lock:
                        command, command_time = self._command, self._command_time
                    telemetry = self._telemetry_snapshot()
                    # Gagal aman ke neutral ketika belum ada perintah baru atau heartbeat kedaluwarsa.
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
        """Kirim PWM ke kanal RC MAVLink; pemetaan servo fisik tetap di autopilot."""
        if self.connection is None or self._released:
            return
        # Nilai ini dikirim sebagai input RC ke autopilot; output servo fisik
        # tetap ditentukan oleh pemetaan fungsi SERVOx di autopilot.
        # List memakai indeks 0-based, sehingga kanal MAVLink 1-based dikurangi satu.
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
        already_released = self._released
        self._released = True
        self._stop_service()
        # Thread layanan mungkin sudah melepas RC sendiri; jangan kirim ulang.
        if not already_released:
            self.release_rc()

    def send_rc(self, steering_pwm: int, throttle_pwm: int) -> None:
        """Antrikan PWM atau kirim langsung jika thread pengirim belum aktif."""
        if self.connection is None or self._released:
            return
        if self._service_thread is not None:
            with self._command_lock:
                # Thread layanan membaca pasangan PWM beserta waktunya secara terkunci.
                self._command = (int(steering_pwm), int(throttle_pwm))
                self._command_time = time.monotonic()
        else:
            self._send_rc_now(steering_pwm, throttle_pwm)

    def close(self) -> None:
        """Hentikan layanan, lepaskan override RC, lalu tutup tautan MAVLink."""
        if self.connection:
            if self._service_thread is not None:
                self._stop_service()
                try:
                    # Netral dahulu, kemudian nol membebaskan override dan menyerahkan radio ke pilot.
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
        """Kirim delapan kanal bernilai nol agar autopilot mengembalikan kendali radio."""
        if self.connection is None:
            return
        # Kirim beberapa kali: satu paket hilang di link telemetry tidak boleh membuat
        # override terakhir bertahan sampai RC_OVERRIDE_TIME habis.
        for attempt in range(3):
            self.connection.mav.rc_channels_override_send(
                self.connection.target_system, self.connection.target_component, *([0] * 8))
            if attempt < 2:
                time.sleep(0.02)
