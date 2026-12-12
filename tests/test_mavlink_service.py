import threading
import time

from pymavlink import mavutil

from usv.hardware import devices
from usv.core.config import load_config
from usv.hardware.devices import (
    SITL_MOTORBOAT_PROFILE_PARAMETERS, MavlinkLink, TelemetryHistory,
    wait_autopilot_heartbeat,
)
from usv.hardware.ports import PortCandidate


class FakeMav:
    def __init__(self):
        self.condition = threading.Condition()
        self.commands = []

    def rc_channels_override_send(self, system, component, *channels):
        with self.condition:
            self.commands.append(channels)
            self.condition.notify_all()

    def wait_for(self, predicate, timeout=1.0):
        with self.condition:
            return self.condition.wait_for(lambda: any(predicate(item) for item in self.commands), timeout)


class FakeConnection:
    target_system = 1
    target_component = 1

    def __init__(self):
        self.mav = FakeMav()

    def recv_match(self, **_kwargs):
        return None

    def close(self):
        pass


class FakeParameterValue:
    def __init__(self, name, value):
        self.param_id = name.encode("ascii")
        self.param_value = value


class FakeParameterMav(FakeMav):
    def __init__(self, connection, values):
        super().__init__()
        self.connection = connection
        self.values = values
        self.requests = []

    def param_request_read_send(self, _system, _component, name, _index):
        parameter = name.decode("ascii")
        self.requests.append(parameter)
        if parameter in self.values:
            self.connection.messages.append(
                FakeParameterValue(parameter, self.values[parameter]))


class FakeParameterConnection(FakeConnection):
    def __init__(self, values):
        self.messages = []
        self.mav = FakeParameterMav(self, values)

    def recv_match(self, **_kwargs):
        return self.messages.pop(0) if self.messages else None


class HeartbeatSequence:
    def __init__(self, messages):
        self.messages = iter(messages)

    def recv_match(self, **_kwargs):
        return next(self.messages, None)


class Heartbeat:
    def __init__(self, vehicle_type, autopilot, system, component=1, base_mode=0):
        self.type = vehicle_type
        self.autopilot = autopilot
        self.system = system
        self.component = component
        self.custom_mode = 0
        self.base_mode = base_mode

    def get_type(self):
        return "HEARTBEAT"

    def get_srcSystem(self):
        return self.system

    def get_srcComponent(self):
        return self.component


class CommandAck:
    def __init__(self, command, result):
        self.command = command
        self.result = result

    def get_type(self):
        return "COMMAND_ACK"


class ArmingMav(FakeMav):
    def __init__(self, connection, result):
        super().__init__()
        self.connection = connection
        self.result = result
        self.long_commands = []

    def command_long_send(self, system, component, command, confirmation, *params):
        self.long_commands.append((system, component, command, confirmation, *params))
        self.connection.messages.append(CommandAck(command, self.result))
        if self.result == mavutil.mavlink.MAV_RESULT_ACCEPTED:
            armed = bool(params[0])
            base_mode = mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED if armed else 0
            self.connection.messages.append(Heartbeat(
                mavutil.mavlink.MAV_TYPE_GROUND_ROVER, 3, system,
                component, base_mode,
            ))


class ArmingConnection(FakeConnection):
    def __init__(self, result=mavutil.mavlink.MAV_RESULT_ACCEPTED):
        self.messages = []
        self.mav = ArmingMav(self, result)

    def recv_match(self, **_kwargs):
        return self.messages.pop(0) if self.messages else None


def make_link(connection):
    link = MavlinkLink.__new__(MavlinkLink)
    link.connection = connection
    link._candidates = []
    link._auto_discovery = False
    link._probe_timeout = 0.1
    link._discovery_timeout = 5.0
    link._rate_hz = None
    link.last_heartbeat = time.monotonic()
    link.heartbeat_timeout = 1.0
    link.autopilot_id = 3
    link.vehicle_type_id = 10
    link.custom_mode = 0
    link.armed = False
    link._last_command_ack = None
    link.firmware_version = None
    link.rc_channels = ()
    link.servo_outputs = ()
    link.steering_channel, link.throttle_channel = 1, 3
    link.heading_deg = link.speed_mps = None
    link.battery_remaining_pct = None
    link.last_battery_update = 0.0
    link.operator_override_channel = None
    link.operator_override_pwm = 1800
    link.manual_override_active = False
    link._telemetry_lock = threading.Lock()
    link._command_lock = threading.Lock()
    link._command = None
    link._command_time = 0.0
    link._service_stop = threading.Event()
    link._service_thread = None
    link._service_error = None
    link._neutral = (1500, 1500)
    link._command_timeout = 0.3
    link._released = False
    link.history = TelemetryHistory()
    return link


def test_heartbeat_probe_ignores_mission_planner_gcs_heartbeat():
    gcs = Heartbeat(mavutil.mavlink.MAV_TYPE_GCS, mavutil.mavlink.MAV_AUTOPILOT_INVALID, 255)
    rover = Heartbeat(mavutil.mavlink.MAV_TYPE_GROUND_ROVER, 3, 1)
    assert wait_autopilot_heartbeat(HeartbeatSequence([gcs, rover]), 0.1) is rover


def test_auto_discovery_respects_one_total_deadline(monkeypatch):
    """All candidates share the configured deadline instead of each getting five seconds."""
    class FakeClock:
        now = 0.0

        def monotonic(self):
            return self.now

    class FakeConnection:
        def __init__(self):
            self.closed = False

        def close(self):
            self.closed = True

    clock = FakeClock()
    monkeypatch.setattr(devices, "time", clock)
    connections = []
    timeouts = []

    def open_connection(_address, **options):
        assert options == {"baud": 57600, "retries": 0}
        connection = FakeConnection()
        connections.append(connection)
        return connection

    def miss_heartbeat(_connection, timeout):
        timeouts.append(timeout)
        clock.now += timeout
        return None

    monkeypatch.setattr(devices.mavutil, "mavlink_connection", open_connection)
    monkeypatch.setattr(devices, "wait_autopilot_heartbeat", miss_heartbeat)
    link = MavlinkLink.__new__(MavlinkLink)
    link._candidates = [
        PortCandidate(f"COM{index}", 57600, "serial") for index in range(1, 21)
    ]
    link._auto_discovery = True
    link._probe_timeout = 0.8
    link._discovery_timeout = 5.0

    assert link._open_connection() is False
    assert clock.now == 5.0
    assert len(timeouts) == 20
    assert all(timeout <= 0.8 for timeout in timeouts)
    assert abs(sum(timeouts) - 5.0) < 1e-9
    assert all(connection.closed for connection in connections)


def test_auto_discovery_falls_through_to_next_candidate(monkeypatch):
    """A failed serial probe is closed before the next SITL endpoint is attempted."""
    class FakeConnection:
        def __init__(self):
            self.closed = False

        def close(self):
            self.closed = True

    connections = []

    def open_connection(_address, **_options):
        connection = FakeConnection()
        connections.append(connection)
        return connection

    heartbeat = Heartbeat(mavutil.mavlink.MAV_TYPE_GROUND_ROVER, 3, 1)
    probes = iter([None, heartbeat])
    monkeypatch.setattr(devices.mavutil, "mavlink_connection", open_connection)
    monkeypatch.setattr(
        devices, "wait_autopilot_heartbeat", lambda _connection, _timeout: next(probes)
    )
    link = MavlinkLink.__new__(MavlinkLink)
    link._candidates = [
        PortCandidate("COM1", 57600, "serial"),
        PortCandidate("tcp:127.0.0.1:5762", None, "SITL TCP"),
    ]
    link._auto_discovery = True
    link._probe_timeout = 0.8
    link._discovery_timeout = 5.0
    link._service_error = None

    assert link._open_connection() is True
    assert connections[0].closed
    assert link.connection is connections[1]
    assert link.autopilot_id == 3


def test_runtime_reader_ignores_gcs_heartbeat():
    gcs = Heartbeat(mavutil.mavlink.MAV_TYPE_GCS, mavutil.mavlink.MAV_AUTOPILOT_INVALID, 255)
    link = make_link(HeartbeatSequence([gcs]))
    link.last_heartbeat = 123.0
    link.autopilot_id = 3
    link.vehicle_type_id = mavutil.mavlink.MAV_TYPE_GROUND_ROVER
    link._read_messages()
    assert link.last_heartbeat == 123.0
    assert link.autopilot_id == 3


def test_set_armed_requires_ack_and_heartbeat_state_confirmation():
    link = make_link(ArmingConnection())

    link.set_armed(True, timeout_s=0.2)

    assert link.armed is True
    command = link.connection.mav.long_commands[0]
    assert command[2] == mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM
    assert command[4] == 1.0
    assert command[5] == 0.0

    link.set_armed(False, timeout_s=0.2)

    assert link.armed is False
    assert link.connection.mav.long_commands[1][4] == 0.0


def test_set_armed_fails_when_autopilot_rejects_command():
    import pytest

    link = make_link(ArmingConnection(mavutil.mavlink.MAV_RESULT_DENIED))

    with pytest.raises(RuntimeError, match="rejected ARM"):
        link.set_armed(True, timeout_s=0.2)
    assert link.armed is False


def test_set_armed_yields_to_manual_override():
    import pytest

    link = make_link(ArmingConnection())
    link.manual_override_active = True

    with pytest.raises(RuntimeError, match="manual override"):
        link.set_armed(True, timeout_s=0.2)

    assert link._released is True
    assert link.connection.mav.long_commands == []


def test_background_service_repeats_commands_and_neutralizes_stale_output():
    link = make_link(FakeConnection())
    try:
        link.start_background(50, 0.3, 1500, 1500)
        link.send_rc(1600, 1550)
        active = (1600, 0, 1550, 0, 0, 0, 0, 0)
        neutral = (1500, 0, 1500, 0, 0, 0, 0, 0)
        assert link.connection.mav.wait_for(lambda command: command == active)
        assert link.connection.mav.wait_for(lambda command: command == neutral)
    finally:
        link.close()
    assert link.connection is None


def test_manual_override_releases_rc_and_ignores_later_commands():
    link = make_link(FakeConnection())
    try:
        link.start_background(50, 0.3, 1500, 1500)
        link.send_rc(1600, 1550)
        link.hand_over_control()
        release = (0, 0, 0, 0, 0, 0, 0, 0)
        assert link.connection.mav.wait_for(lambda command: command == release)
        # After handover the companion must not keep overriding the pilot.
        link.send_rc(1600, 1550)
        assert link._released is True
        assert link._service_thread is None
    finally:
        link.close()


class RcChannels:
    def __init__(self, **channels):
        self.__dict__.update(channels)

    def get_type(self):
        return "RC_CHANNELS"


class MessageConnection(FakeConnection):
    def __init__(self):
        super().__init__()
        self.messages = []

    def recv_match(self, **_kwargs):
        return self.messages.pop(0) if self.messages else None


def test_switch_takeover_releases_rc_from_service_thread():
    connection = MessageConnection()
    link = make_link(connection)
    link.operator_override_channel = 7
    try:
        link.start_background(50, 0.3, 1500, 1500)
        link.send_rc(1600, 1550)
        assert connection.mav.wait_for(lambda command: command == (1600, 0, 1550, 0, 0, 0, 0, 0))
        connection.messages.append(RcChannels(chan7_raw=1900))
        assert connection.mav.wait_for(lambda command: command == (0,) * 8)
        assert link._released is True
        # release_rc mengirim tiga paket nol berjeda; tunggu burst selesai sebelum mengukur.
        time.sleep(0.1)
        # Setelah takeover companion tidak boleh meng-override pilot lagi.
        link.send_rc(1700, 1600)
        sent = len(connection.mav.commands)
        time.sleep(0.15)
        assert len(connection.mav.commands) == sent
    finally:
        link.close()


def test_unavailable_override_channel_value_does_not_trigger_takeover():
    connection = MessageConnection()
    link = make_link(connection)
    link.operator_override_channel = 7
    connection.messages.extend([RcChannels(chan7_raw=65535), RcChannels(chan7_raw=0)])
    link._read_messages()
    assert link.manual_override_active is False


def test_switch_below_threshold_does_not_trigger_takeover():
    connection = MessageConnection()
    link = make_link(connection)
    link.operator_override_channel = 7
    connection.messages.append(RcChannels(chan7_raw=1100))
    link._read_messages()
    assert link.manual_override_active is False
    connection.messages.append(RcChannels(chan7_raw=1900))
    link._read_messages()
    assert link.manual_override_active is True


def test_rc_stream_is_requested_only_when_takeover_channel_configured():
    connection = ArmingConnection()
    link = make_link(connection)
    link._request_rc_stream()
    assert connection.mav.long_commands == []
    link.operator_override_channel = 7
    link._request_rc_stream()
    command = connection.mav.long_commands[0]
    assert command[2] == mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL
    assert command[4] == float(mavutil.mavlink.MAVLINK_MSG_ID_RC_CHANNELS)


def test_reconnect_replaces_dead_connection(monkeypatch):
    import usv.hardware.devices as hardware

    old = FakeConnection()
    new = FakeConnection()
    link = make_link(old)
    link._candidates = [type("Candidate", (), {
        "connection": "fake", "baud": 0, "description": "fake",
    })()]
    heartbeat = Heartbeat(mavutil.mavlink.MAV_TYPE_GROUND_ROVER, 3, 1)
    monkeypatch.setattr(hardware.mavutil, "mavlink_connection", lambda *args, **kwargs: new)
    monkeypatch.setattr(hardware, "wait_autopilot_heartbeat", lambda *args, **kwargs: heartbeat)
    assert link.reconnect() is True
    assert link.connection is new
    assert link.autopilot_id == 3


def test_telemetry_history_returns_closest_sample_within_tolerance():
    from usv.core.types import VehicleTelemetry

    history = TelemetryHistory(max_samples=3, tolerance_s=0.2)
    history.append(VehicleTelemetry(timestamp=1.0))
    history.append(VehicleTelemetry(timestamp=2.0))
    assert history.at(1.05).timestamp == 1.0
    assert history.at(1.95).timestamp == 2.0
    assert history.at(1.5) is None
    history.clear()
    assert len(history) == 0


def test_sitl_profile_reads_frame_rc_calibration_and_environment_parameters():
    connection = FakeParameterConnection(SITL_MOTORBOAT_PROFILE_PARAMETERS.copy())
    link = make_link(connection)

    assert link.verify_sitl_boat_profile() == SITL_MOTORBOAT_PROFILE_PARAMETERS
    assert connection.mav.requests == list(SITL_MOTORBOAT_PROFILE_PARAMETERS)


def live_boat_parameters():
    parameters = {
        "RCMAP_ROLL": 2,
        "RCMAP_THROTTLE": 4,
        "RC2_MIN": 1100,
        "RC2_TRIM": 1540,
        "RC2_MAX": 1900,
        "RC4_MIN": 1000,
        "RC4_TRIM": 1520,
        "RC4_MAX": 2000,
        "SERVO5_MIN": 1100,
        "SERVO5_TRIM": 1500,
        "SERVO5_MAX": 1900,
        "SERVO6_MIN": 1000,
        "SERVO6_TRIM": 1500,
        "SERVO6_MAX": 2000,
    }
    for channel in range(1, 17):
        parameters[f"SERVO{channel}_FUNCTION"] = 0
    parameters["SERVO5_FUNCTION"] = 26
    parameters["SERVO6_FUNCTION"] = 70
    return parameters


def test_live_boat_mapping_is_detected_and_calibration_adapted_read_only():
    connection = FakeParameterConnection(live_boat_parameters())
    link = make_link(connection)
    config = load_config()

    mapping = link.auto_configure_live_boat(config)

    assert mapping["steering_rc_channel"] == 2
    assert mapping["throttle_rc_channel"] == 4
    assert mapping["steering_servo_outputs"] == [5]
    assert mapping["throttle_servo_outputs"] == [6]
    assert config["mavlink"]["steering_channel"] == 2
    assert config["mavlink"]["throttle_channel"] == 4
    assert config["control"]["steering_pwm_center"] == 1540
    assert config["control"]["throttle_pwm_stop"] == 1520
    assert config["control"]["throttle_pwm_min"] == 1520
    assert link.steering_channel == 2
    assert link.throttle_channel == 4
    assert connection.mav.commands == []
    assert all(not name.endswith(("_SET", "_SAVE")) for name in connection.mav.requests)


def test_live_boat_mapping_rejects_non_ardupilot_without_sending_rc():
    connection = FakeParameterConnection({})
    link = make_link(connection)
    link.autopilot_id = 12

    try:
        link.auto_configure_live_boat(load_config())
    except ValueError as error:
        assert "only ArduPilot Rover/Boat" in str(error)
        assert connection.mav.commands == []
    else:
        raise AssertionError("unsupported autopilot must not be auto-configured")


def test_live_boat_mapping_accepts_multiple_outputs_per_function():
    parameters = live_boat_parameters()
    parameters["SERVO1_FUNCTION"] = 26
    parameters["SERVO2_FUNCTION"] = 26
    parameters["SERVO3_FUNCTION"] = 70
    parameters["SERVO4_FUNCTION"] = 70
    parameters["SERVO5_FUNCTION"] = 0
    parameters["SERVO6_FUNCTION"] = 0
    parameters.update({
        "SERVO1_MIN": 1100, "SERVO1_TRIM": 1500, "SERVO1_MAX": 1900,
        "SERVO2_MIN": 1050, "SERVO2_TRIM": 1500, "SERVO2_MAX": 1950,
        "SERVO3_MIN": 1000, "SERVO3_TRIM": 1500, "SERVO3_MAX": 2000,
        "SERVO4_MIN": 1050, "SERVO4_TRIM": 1520, "SERVO4_MAX": 1950,
    })
    connection = FakeParameterConnection(parameters)
    link = make_link(connection)

    mapping = link.auto_configure_live_boat(load_config())

    assert mapping["steering_servo_outputs"] == [1, 2]
    assert mapping["throttle_servo_outputs"] == [3, 4]
    assert mapping["steering_servo2_min"] == 1050
    assert mapping["throttle_servo4_trim"] == 1520
    assert connection.mav.commands == []


def test_live_boat_mapping_rejects_missing_servo_functions_without_rc_output():
    parameters = live_boat_parameters()
    parameters["SERVO5_FUNCTION"] = 0
    parameters["SERVO6_FUNCTION"] = 0
    connection = FakeParameterConnection(parameters)
    link = make_link(connection)

    try:
        link.auto_configure_live_boat(load_config())
    except ValueError as error:
        assert "Could not detect" in str(error)
        assert connection.mav.commands == []
    else:
        raise AssertionError("missing servo mapping must fail closed")


def test_sitl_profile_rejects_twin_thruster_skid_functions_as_wrong_model():
    parameters = SITL_MOTORBOAT_PROFILE_PARAMETERS.copy()
    parameters.update({"SERVO1_FUNCTION": 73, "SERVO3_FUNCTION": 74})
    connection = FakeParameterConnection(parameters)
    link = make_link(connection)

    try:
        link.verify_sitl_boat_profile()
    except ValueError as error:
        assert "SERVO1_FUNCTION=73 (expected 26)" in str(error)
        assert "No RC override has been sent" in str(error)
    else:
        raise AssertionError("twin-thruster skid profile should be rejected")


def test_sitl_profile_rejects_different_simulation_environment():
    parameters = SITL_MOTORBOAT_PROFILE_PARAMETERS.copy()
    parameters["SIM_WIND_SPD"] = 3.0
    connection = FakeParameterConnection(parameters)
    link = make_link(connection)

    try:
        link.verify_sitl_boat_profile()
    except ValueError as error:
        assert "SIM_WIND_SPD=3 (expected 0)" in str(error)
    else:
        raise AssertionError("different SITL wind profile should be rejected")


def test_sitl_profile_rejects_mixed_functions_without_writing_parameters():
    parameters = SITL_MOTORBOAT_PROFILE_PARAMETERS.copy()
    parameters["SERVO1_FUNCTION"] = 73
    connection = FakeParameterConnection(parameters)
    link = make_link(connection)

    try:
        link.verify_sitl_boat_profile()
    except ValueError as error:
        assert "SITL profile mismatch" in str(error)
        assert "No RC override has been sent" in str(error)
    else:
        raise AssertionError("incorrect SITL output mapping should be rejected")
    assert connection.mav.requests == list(SITL_MOTORBOAT_PROFILE_PARAMETERS)


def test_read_parameter_times_out_when_autopilot_does_not_reply():
    link = make_link(FakeParameterConnection({}))

    try:
        link.read_parameter("SERVO1_FUNCTION", timeout_s=0.01, attempts=1)
    except TimeoutError as error:
        assert "SERVO1_FUNCTION" in str(error)
    else:
        raise AssertionError("missing parameter reply should time out")
