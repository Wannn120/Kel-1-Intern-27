from usv.hardware.ports import discover_mavlink_candidates


def test_explicit_mavlink_connection_is_used_alone():
    candidates = discover_mavlink_candidates([57600, 115200], ["udp:127.0.0.1:14550"], "COM7")
    assert len(candidates) == 1
    assert candidates[0].connection == "COM7"
    assert candidates[0].baud == 57600


def test_auto_discovery_keeps_udp_fallbacks():
    candidates = discover_mavlink_candidates([], ["udp:127.0.0.1:14550"], "auto")
    assert candidates[-1].connection == "udp:127.0.0.1:14550"


def test_auto_discovery_probes_local_sitl_tcp_before_udp():
    candidates = discover_mavlink_candidates(
        [], ["udp:127.0.0.1:14550"], "auto", ["tcp:127.0.0.1:5762"]
    )
    connections = [candidate.connection for candidate in candidates]
    assert "tcp:127.0.0.1:5762" in connections
    assert connections.index("tcp:127.0.0.1:5762") < connections.index("udp:127.0.0.1:14550")
