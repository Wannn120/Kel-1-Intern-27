"""Penemuan kandidat koneksi MAVLink serial, TCP, dan UDP."""

from dataclasses import dataclass


@dataclass(frozen=True)
class PortCandidate:
    """Deskripsi satu kandidat endpoint MAVLink beserta baud dan keterangan."""

    connection: str
    baud: int | None = None
    description: str = ""


def discover_mavlink_candidates(baud_rates: list[int], udp_endpoints: list[str],
                                configured: str = "auto",
                                tcp_endpoints: list[str] | None = None) -> list[PortCandidate]:
    """Bangun daftar kandidat: endpoint terkonfigurasi, port serial, TCP SITL, lalu UDP."""
    if configured != "auto":
        # Untuk port serial gunakan baud pertama; endpoint jaringan tidak memakai baud.
        baud = baud_rates[0] if configured.upper().startswith("COM") or configured.startswith("/") else None
        return [PortCandidate(configured, baud, "configured")]
    candidates: list[PortCandidate] = []
    # Tambahkan seluruh pasangan port/baud; serial opsional sehingga ketiadaan paket tidak fatal.
    try:
        from serial.tools import list_ports
        for port in list_ports.comports():
            for baud in baud_rates:
                candidates.append(PortCandidate(port.device, baud, port.description or "serial"))
    except ImportError:
        pass
    # Urutan ini mencoba endpoint TCP SITL sebelum UDP fallback.
    candidates.extend(PortCandidate(endpoint, None, "SITL TCP") for endpoint in (tcp_endpoints or []))
    candidates.extend(PortCandidate(endpoint, None, "UDP fallback") for endpoint in udp_endpoints)
    return candidates
