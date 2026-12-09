from dataclasses import dataclass


@dataclass(frozen=True)
class PortCandidate:
    connection: str
    baud: int | None = None
    description: str = ""


def discover_mavlink_candidates(baud_rates: list[int], udp_endpoints: list[str],
                                configured: str = "auto",
                                tcp_endpoints: list[str] | None = None) -> list[PortCandidate]:
    if configured != "auto":
        baud = baud_rates[0] if configured.upper().startswith("COM") or configured.startswith("/") else None
        return [PortCandidate(configured, baud, "configured")]
    candidates: list[PortCandidate] = []
    try:
        from serial.tools import list_ports
        for port in list_ports.comports():
            for baud in baud_rates:
                candidates.append(PortCandidate(port.device, baud, port.description or "serial"))
    except ImportError:
        pass
    candidates.extend(PortCandidate(endpoint, None, "SITL TCP") for endpoint in (tcp_endpoints or []))
    candidates.extend(PortCandidate(endpoint, None, "UDP fallback") for endpoint in udp_endpoints)
    return candidates
