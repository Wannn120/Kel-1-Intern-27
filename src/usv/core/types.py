"""Tipe data bersama untuk status, deteksi, keputusan, dan telemetri USV."""

from dataclasses import dataclass
from enum import Enum


class MissionState(str, Enum):
    """Tahapan alur misi; nilai enum digunakan sebagai label status."""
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
    """Satu deteksi objek beserta posisi kotak dan status pelacakan."""
    # Nama kelas objek hasil model atau pelacakan.
    label: str
    # Tingkat keyakinan deteksi, biasanya rentang 0 sampai 1.
    confidence: float
    # Koordinat piksel kiri kotak deteksi.
    x: float
    # Koordinat piksel atas kotak deteksi.
    y: float
    # Lebar kotak deteksi dalam piksel.
    width: float
    # Tinggi kotak deteksi dalam piksel.
    height: float
    # True jika deteksi diteruskan oleh pelacak antar-frame.
    tracked: bool = False

    @property
    def center_x(self) -> float:
        """Koordinat horizontal pusat kotak deteksi."""
        return self.x + self.width / 2

    @property
    def area(self) -> float:
        """Luas kotak dalam satuan piksel; digunakan untuk penyaringan ukuran."""
        return self.width * self.height


@dataclass(frozen=True)
class MissionTransition:
    """Catatan perpindahan status misi beserta waktu dan alasannya."""
    # Waktu tercatatnya perpindahan status, dalam detik.
    at: float
    # Status sebelum transisi.
    previous: MissionState
    # Status setelah transisi.
    current: MissionState
    # Alasan singkat yang memicu transisi atau keputusan.
    reason: str = ""


@dataclass(frozen=True)
class MissionDecision:
    """Hasil keputusan kontrol untuk satu siklus misi."""
    # Tahap misi yang sedang berlaku saat keputusan diterbitkan.
    state: MissionState
    # Posisi horizontal target; None jika belum ada target.
    target_x: float | None
    # Nama objek target; None bila target belum dipilih.
    target_label: str | None
    # Pengali atau nilai kecepatan yang dianjurkan kontrol.
    speed_hint: float
    # Koreksi kemudi tambahan, positif atau negatif.
    steer_bias: float = 0.0
    # True meminta kendaraan dihentikan.
    stop: bool = False
    # Menandai bahwa foto kontak sudah diproses.
    photo_taken: bool = False
    # Alasan singkat yang memicu transisi atau keputusan.
    reason: str = ""
    # Jarak estimasi ke target dalam meter; None bila belum tersedia.
    distance_m: float | None = None


@dataclass(frozen=True)
class VehicleTelemetry:
    """Cuplikan telemetri kendaraan yang disinkronkan dengan frame kamera."""
    # Status koneksi MAVLink yang terakhir.
    heartbeat_ok: bool = False
    # Status ARM dari bit MAV_MODE_FLAG_SAFETY_ARMED pada heartbeat.
    armed: bool | None = None
    # Arah kendaraan dalam derajat.
    heading_deg: float | None = None
    # Kecepatan kendaraan dalam meter/detik.
    speed_mps: float | None = None
    # Persentase baterai tersisa.
    battery_remaining_pct: int | None = None
    # Umur data baterai saat cuplikan telemetri dibuat, dalam detik.
    battery_age_s: float | None = None
    # True jika operator sedang mengambil alih kendali.
    manual_override_active: bool = False
    # Waktu penerimaan data telemetri dalam detik.
    timestamp: float = 0.0
    # Identitas autopilot dan tipe kendaraan dari heartbeat MAVLink.
    autopilot_id: int | None = None
    # Tipe kendaraan yang dilaporkan autopilot.
    vehicle_type_id: int | None = None
    # Mode khusus autopilot, jika tersedia.
    custom_mode: int | None = None
    # Versi firmware yang dilaporkan kendaraan.
    firmware_version: str | None = None
    # Nilai kanal RC sesuai urutan perangkat; None berarti belum tersedia.
    rc_channels: tuple[int | None, ...] = ()
    # Nilai PWM keluaran servo.
    servo_outputs: tuple[int | None, ...] = ()
