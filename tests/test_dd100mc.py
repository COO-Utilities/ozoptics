"""Tests for the OZ Optics DD-100-MC attenuator controller (dd100mc.py).

Most tests drive the controller through ``FakeSocket``, an in-memory stand-in
for the TCP socket that records what was sent and replays canned replies.
A few tests use a real loopback TCP server to exercise connect/disconnect.
"""
# pylint: disable=protected-access,redefined-outer-name
import socket
import threading

import pytest

import dd100mc
from dd100mc import OZController, OzResponse, ResponseType


class FakeSocket:
    """In-memory socket: each recv() returns the next queued reply chunk."""

    def __init__(self, replies=None, send_error=None, shutdown_error=None):
        self.replies = list(replies or [])
        self.sent = []
        self.blocking = True
        self.timeout = None
        self.closed = False
        self.send_error = send_error
        self.shutdown_error = shutdown_error

    def queue(self, *chunks):
        """Queue reply chunks (str or bytes)."""
        for chunk in chunks:
            self.replies.append(chunk.encode() if isinstance(chunk, str) else chunk)

    def recv(self, _size):
        """Return the next chunk; mimic blocking/non-blocking when empty."""
        if self.replies:
            chunk = self.replies.pop(0)
            return chunk.encode() if isinstance(chunk, str) else chunk
        if not self.blocking:
            raise BlockingIOError
        return b""

    def send(self, data):
        """Record sent data."""
        if self.send_error:
            raise self.send_error
        self.sent.append(data.decode())
        return len(data)

    def setblocking(self, flag):
        """Track blocking mode."""
        self.blocking = flag

    def settimeout(self, timeout):
        """Track timeout."""
        self.timeout = timeout

    def shutdown(self, _how):
        """Optionally fail on shutdown."""
        if self.shutdown_error:
            raise self.shutdown_error

    def close(self):
        """Mark closed."""
        self.closed = True


@pytest.fixture(autouse=True)
def no_sleep(monkeypatch):
    """Skip the controller's settle delays."""
    monkeypatch.setattr(dd100mc.time, "sleep", lambda _s: None)


@pytest.fixture
def controller():
    """Controller that is not connected (console output only, no log file)."""
    return OZController(log=False)


@pytest.fixture
def fake():
    """Fresh fake socket."""
    return FakeSocket()


@pytest.fixture
def conn(controller, fake):
    """Controller 'connected' to a FakeSocket."""
    controller.socket = fake
    controller._set_connected(True)
    return controller


# --------------------------------------------------------------------------
# Construction and trivial methods
# --------------------------------------------------------------------------
def test_initialization_defaults(controller):
    """A new controller is disconnected and in a clean state."""
    assert not controller.connected
    assert not controller.is_connected()
    assert controller.socket is None
    assert controller.current_attenuation is None
    assert controller.current_position is None
    assert controller.current_diff is None
    assert controller.init_attenuation is None
    assert controller.configuration == ""
    assert not controller.is_homed()
    assert not controller.is_initialized()


def test_initialization_with_initial_attenuation():
    """init_atten is stored for use by initialize()."""
    ctrl = OZController(log=False, init_atten=12.5)
    assert ctrl.init_attenuation == 12.5


def test_initialization_with_logging(tmp_path, monkeypatch):
    """With log=True a logger is attached and a log file is created."""
    monkeypatch.chdir(tmp_path)
    ctrl = OZController(log=True, logfile="oztest")
    assert ctrl.logger is not None
    assert (tmp_path / "oztest.log").exists()


def test_loop_and_limits(controller):
    """The attenuator has no servo loop or reported limits."""
    assert controller.close_loop() is True
    assert controller.is_loop_closed() is True
    assert controller.get_limits() is None


# --------------------------------------------------------------------------
# Connection handling
# --------------------------------------------------------------------------
def test_connection_fail(controller):
    """Connecting to a port nobody is listening on fails cleanly."""
    with socket.socket() as probe:
        probe.bind(("127.0.0.1", 0))
        free_port = probe.getsockname()[1]
    controller.connect("127.0.0.1", free_port)
    assert not controller.connected
    assert controller.status < 0


@pytest.mark.parametrize("host,port", [
    (127001, 50000),         # host not a string
    ("127.0.0.1", "50000"),  # port not an int
])
def test_connect_invalid_params(controller, host, port):
    """Invalid connection params are rejected without opening a socket."""
    controller.connect(host, port)
    assert not controller.connected
    assert controller.socket is None


@pytest.mark.parametrize("con_type", ["serial", "bogus"])
def test_connect_unsupported_type(controller, con_type):
    """Only tcp connections are supported."""
    controller.connect("127.0.0.1", 50000, con_type=con_type)
    assert not controller.connected
    assert controller.socket is None


@pytest.fixture
def tcp_server():
    """Loopback server that accepts connections and sends a stale greeting."""
    server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    server.bind(("127.0.0.1", 0))
    server.listen(2)
    accepted = []

    def serve():
        while True:
            try:
                client, _ = server.accept()
            except OSError:
                return
            client.sendall(b"stale data\r\n")
            accepted.append(client)

    thread = threading.Thread(target=serve, daemon=True)
    thread.start()
    yield server.getsockname()[1]
    server.close()
    for client in accepted:
        client.close()


def test_connect_and_disconnect(controller, tcp_server):
    """Connect to a real TCP server, then disconnect."""
    controller.connect("127.0.0.1", tcp_server)
    assert controller.is_connected()
    assert controller.socket is not None

    controller.disconnect()
    assert not controller.is_connected()
    assert controller.socket is None


def test_connect_twice_reports_already_connected(controller, tcp_server):
    """A second connect on the same socket is treated as success (EISCONN)."""
    controller.connect("127.0.0.1", tcp_server)
    first_socket = controller.socket
    controller.connect("127.0.0.1", tcp_server)
    assert controller.is_connected()
    assert controller.socket is first_socket
    controller.disconnect()


def test_connect_clears_stale_input(controller, tcp_server, monkeypatch):
    """Pending bytes in the socket are drained on connect."""
    cleared = []
    original = OZController._clear_socket

    def spy(self):
        cleared.append(True)
        original(self)

    monkeypatch.setattr(OZController, "_clear_socket", spy)
    controller.connect("127.0.0.1", tcp_server)
    assert cleared
    controller.disconnect()


def test_disconnect_when_not_connected(controller):
    """Disconnecting while disconnected only warns."""
    controller.disconnect()
    assert not controller.connected
    assert "Already disconnected" in controller.status_string


def test_disconnect_with_socket_error(conn, fake):
    """A shutdown error still leaves the controller disconnected."""
    fake.shutdown_error = OSError(57, "Socket is not connected")
    conn.disconnect()
    assert not conn.connected
    assert conn.socket is None
    assert "Disconnection error" in conn.status_string


def test_clear_socket_drains_buffer(conn, fake):
    """_clear_socket reads until empty and restores blocking mode."""
    fake.queue("junk1", "junk2")
    conn._clear_socket()
    assert not fake.replies
    assert fake.blocking


def test_clear_socket_without_socket(controller):
    """_clear_socket is a no-op with no socket."""
    controller._clear_socket()


# --------------------------------------------------------------------------
# Command validation and sending
# --------------------------------------------------------------------------
def test_verify_command_not_connected(controller):
    """Commands are refused when not connected."""
    assert not controller._verify_send_command("A?")


@pytest.mark.parametrize("cmd", ["A?", "a?", "S?", "H", "F", "B", "RST", "CD", "S+"])
def test_verify_valid_commands(conn, cmd):
    """Known commands are accepted (case-insensitive)."""
    assert conn._verify_send_command(cmd)


def test_verify_invalid_command(conn):
    """Unknown commands are rejected unless flagged custom."""
    assert not conn._verify_send_command("XYZ")
    assert conn._verify_send_command("XYZ", custom_command=True)


def test_send_command_formats_parameters(conn, fake):
    """Parameter commands append their arguments and CRLF."""
    assert conn._send_command("A", 36.5)
    assert conn._send_command("S", 1200)
    assert conn._send_command("S+", 5)
    assert fake.sent == ["A36.5\r\n", "S1200\r\n", "S+5\r\n"]
    assert fake.timeout == 30


def test_send_command_ignores_params_for_plain_commands(conn, fake):
    """Arguments to non-parameter commands are dropped."""
    assert conn._send_command("A?", 99)
    assert fake.sent == ["A?\r\n"]


def test_send_command_rejects_invalid(conn, fake):
    """Invalid commands are never written to the socket."""
    assert not conn._send_command("NOPE")
    assert not fake.sent


def test_send_custom_command(conn, fake):
    """Custom commands bypass the whitelist."""
    assert conn._send_command("EVA?", custom_command=True)
    assert fake.sent == ["EVA?\r\n"]


def test_send_command_not_connected(controller):
    """Sending while disconnected fails."""
    assert not controller._send_command("A?")


def test_send_serial_command_not_connected(controller):
    """The low-level sender also checks the connection."""
    assert not controller._send_serial_command("A?")


def test_send_command_socket_error(conn, fake):
    """A socket error during send is reported and returns False."""
    fake.send_error = socket.error(32, "Broken pipe")
    assert not conn._send_command("A?")
    assert "Command send error" in conn.status_string


# --------------------------------------------------------------------------
# Response parsing
# --------------------------------------------------------------------------
@pytest.mark.parametrize("raw,rtype,value", [
    ("Pos:1234\r\nDone", ResponseType.POS, 1234),
    ("Atten:36.50(dB)\r\nDone", ResponseType.ATTEN, 36.5),
    ("ATTEN:12.25", ResponseType.ATTEN, 12.25),
    ("Atten:unknown\r\nDone", ResponseType.ATTEN, None),
    ("Diff=0.75\r\nDone", ResponseType.DIFF, 0.75),
    ("Config: DD-100-MC\r\nDone", ResponseType.STRING, "Config: DD-100-MC\r\nDone"),
])
def test_parse_response_types(controller, raw, rtype, value):
    """Each reply form maps to the right ResponseType and value."""
    resp = controller._parse_response(raw)
    assert resp == OzResponse(rtype, value)


def test_parse_response_both(controller):
    """D returns both attenuation and step position."""
    resp = controller._parse_response("Atten:10.00(dB) Pos:500\r\nDone")
    assert resp.type == ResponseType.BOTH
    assert resp.value == {"pos": 500, "atten": 10.0}
    assert controller.current_position == 500
    assert controller.current_attenuation == 10.0


def test_parse_response_updates_state(controller):
    """Parsing caches the latest position, attenuation and diff."""
    controller._parse_response("Pos:42 Done")
    assert controller.current_position == 42
    controller._parse_response("Atten:5.5(dB) Done")
    assert controller.current_attenuation == 5.5
    controller._parse_response("Diff=1.5 Done")
    assert controller.current_diff == 1.5
    assert controller.current_position == 0  # homing resets position


def test_parse_response_error_string(controller):
    """A reply containing 'Error' is an ERROR response."""
    resp = controller._parse_response("Error-2\r\n")
    assert resp == OzResponse(ResponseType.ERROR, "Error-2")


@pytest.mark.parametrize("raw,message", [
    ("Pos:abc Done", "Error parsing position"),
    ("Atten:xx(dB) Done", "Error parsing attenuation"),
    ("ATTEN:xx", "Error parsing ATTENuation"),
    ("Diff=xx Done", "Error parsing diff"),
])
def test_parse_response_bad_values(controller, raw, message):
    """Unparseable numbers yield an ERROR carrying the parse message."""
    resp = controller._parse_response(raw)
    assert resp == OzResponse(ResponseType.ERROR, message)


@pytest.mark.parametrize("code,message", [
    ("Done", "No error."),
    ("Error-2", "Bad command.  The command is ignored."),
    ("Error-5", "Home sensor error.  Return unit to factory for repair."),
    ("Error-6", "Overflow.  The command is ignored."),
    ("Error-7", "Motor voltage exceeds safe limits"),
    ("Error-6\r\n", "Overflow.  The command is ignored."),
    ("Error-99", "Unknown error"),
])
def test_return_parse_error(controller, code, message):
    """Controller error codes map to human-readable messages."""
    assert controller._return_parse_error(code) == message


# --------------------------------------------------------------------------
# Reading replies
# --------------------------------------------------------------------------
def test_read_reply_single_chunk(conn, fake):
    """A complete reply in one recv is parsed."""
    fake.queue("Pos:100\r\nDone\r\n")
    assert conn._read_reply() == OzResponse(ResponseType.POS, 100)


def test_read_reply_multiple_chunks(conn, fake):
    """Replies split across recv calls are reassembled."""
    fake.queue("Atten:2", "0.50(dB)\r\n", "Done\r\n")
    assert conn._read_reply() == OzResponse(ResponseType.ATTEN, 20.5)


def test_read_reply_controller_error(conn, fake):
    """An error code without Done is decoded via the error table."""
    fake.queue("Error-6")
    resp = conn._read_reply()
    assert resp == OzResponse(ResponseType.ERROR, "Overflow.  The command is ignored.")


def test_read_reply_error_with_done(conn, fake):
    """An error reply that also contains Done is returned raw as ERROR."""
    fake.queue("Error-2\r\nDone")
    resp = conn._read_reply()
    assert resp.type == ResponseType.ERROR


def test_read_reply_timeout(conn, fake):
    """No Done after several reads returns None."""
    fake.queue("partial")
    assert conn._read_reply() is None
    assert "timed out" in conn.status_string


def test_read_reply_ignores_bad_utf8(conn, fake):
    """Undecodable bytes are dropped rather than raising."""
    fake.queue(b"Pos:7\xff\r\nDone")
    assert conn._read_reply() == OzResponse(ResponseType.POS, 7)


def test_read_from_controller(conn, fake):
    """Non-blocking raw read returns whatever is available."""
    fake.queue("Hello")
    assert conn.read_from_controller() == "Hello"
    assert conn.read_from_controller() == ""
    assert fake.blocking


# --------------------------------------------------------------------------
# Homing and initialization
# --------------------------------------------------------------------------
def test_home_success(conn, fake):
    """Homing succeeds on a Diff reply."""
    conn.current_attenuation = 10.0
    fake.queue("Diff=0.12\r\nDone")
    assert conn.home()
    assert conn.is_homed()
    assert fake.sent == ["H\r\n"]
    assert conn.current_position == 0
    assert conn.current_attenuation is None


def test_home_already_homed(conn, fake):
    """Homing when already homed sends nothing."""
    conn.homed = True
    assert conn.home()
    assert not fake.sent


def test_home_error(conn, fake):
    """A controller error leaves the unit un-homed."""
    fake.queue("Error-5")
    assert not conn.home()
    assert not conn.is_homed()


def test_home_not_connected(controller):
    """Homing requires a connection."""
    assert not controller.home()


def test_initialize_without_initial_attenuation(conn, fake):
    """With no init_atten the current position is trusted."""
    assert conn.initialize()
    assert conn.is_homed()
    assert conn.is_initialized()
    assert not fake.sent


def test_initialize_with_initial_attenuation(fake):
    """With init_atten the unit homes, then moves to that attenuation."""
    ctrl = OZController(log=False, init_atten=15.0)
    ctrl.socket = fake
    ctrl._set_connected(True)
    fake.queue("Diff=0.1\r\nDone", "Pos:900\r\nDone", "Atten:15.00(dB)\r\nDone")
    assert ctrl.initialize()
    assert ctrl.is_initialized()
    assert fake.sent == ["H\r\n", "A15.0\r\n", "A?\r\n"]


def test_initialize_home_fails(fake):
    """Initialization fails if homing fails."""
    ctrl = OZController(log=False, init_atten=15.0)
    ctrl.socket = fake
    ctrl._set_connected(True)
    fake.queue("Error-5")
    assert not ctrl.initialize()
    assert not ctrl.is_initialized()


def test_initialize_set_attenuation_fails(fake):
    """Initialization fails if the initial attenuation is not reached."""
    ctrl = OZController(log=False, init_atten=15.0)
    ctrl.socket = fake
    ctrl._set_connected(True)
    fake.queue("Diff=0.1\r\nDone", "Error-6")
    assert not ctrl.initialize()
    assert not ctrl.is_initialized()


# --------------------------------------------------------------------------
# Attenuation
# --------------------------------------------------------------------------
@pytest.mark.parametrize("atten", [None, -0.01, 60.01, 100])
def test_set_attenuation_out_of_range(conn, fake, atten):
    """Out-of-range attenuations are rejected before sending."""
    assert not conn.set_attenuation(atten)
    assert not fake.sent


@pytest.mark.parametrize("atten", [0.0, 36.5, 60.0])
def test_set_attenuation_success(conn, fake, atten):
    """A move is confirmed by reading back the attenuation."""
    fake.queue("Pos:1000\r\nDone", f"Atten:{atten:.2f}(dB)\r\nDone")
    assert conn.set_attenuation(atten)
    assert fake.sent == [f"A{atten}\r\n", "A?\r\n"]
    assert conn.current_attenuation == atten


def test_set_attenuation_not_achieved(conn, fake):
    """A read-back mismatch is a failure."""
    fake.queue("Pos:1000\r\nDone", "Atten:36.40(dB)\r\nDone")
    assert not conn.set_attenuation(36.5)


def test_set_attenuation_controller_error(conn, fake):
    """A controller error on the move is a failure."""
    fake.queue("Error-6")
    assert not conn.set_attenuation(36.5)
    assert fake.sent == ["A36.5\r\n"]


def test_set_attenuation_unexpected_reply(conn, fake):
    """A non-position reply to A<n> is a failure."""
    fake.queue("Something\r\nDone")
    assert not conn.set_attenuation(36.5)


def test_set_attenuation_not_connected(controller):
    """Setting attenuation requires a connection."""
    assert not controller.set_attenuation(10.0)


def test_get_attenuation(conn, fake):
    """A? returns the attenuation in dB."""
    fake.queue("Atten:22.75(dB)\r\nDone")
    assert conn.get_attenuation() == 22.75
    assert fake.sent == ["A?\r\n"]


def test_get_attenuation_error(conn, fake):
    """A controller error yields None."""
    fake.queue("Error-2")
    assert conn.get_attenuation() is None


def test_get_attenuation_wrong_type(conn, fake):
    """A non-attenuation reply yields None."""
    fake.queue("Pos:5\r\nDone")
    assert conn.get_attenuation() is None


def test_get_attenuation_not_connected(controller):
    """Getting attenuation requires a connection."""
    assert controller.get_attenuation() is None


# --------------------------------------------------------------------------
# Position and stepping
# --------------------------------------------------------------------------
def test_set_pos_success(conn, fake):
    """S<n> moves and then refreshes the attenuation."""
    fake.queue("Pos:1200\r\nDone", "Atten:30.00(dB)\r\nDone")
    assert conn.set_pos(1200)
    assert fake.sent == ["S1200\r\n", "A?\r\n"]
    assert conn.current_position == 1200
    assert conn.current_attenuation == 30.0


def test_set_pos_not_achieved(conn, fake):
    """A position mismatch is a failure."""
    fake.queue("Pos:1199\r\nDone")
    assert not conn.set_pos(1200)


def test_set_pos_controller_error(conn, fake):
    """A controller error on the move is a failure."""
    fake.queue("Error-6")
    assert not conn.set_pos(999999)


def test_set_pos_unexpected_reply(conn, fake):
    """A non-position reply is a failure."""
    fake.queue("Atten:1.00(dB)\r\nDone")
    assert not conn.set_pos(1200)


def test_set_pos_not_connected(controller):
    """Setting position requires a connection."""
    assert not controller.set_pos(100)


def test_get_pos(conn, fake):
    """S? returns the step position."""
    fake.queue("Pos:4321\r\nDone")
    assert conn.get_pos() == 4321
    assert fake.sent == ["S?\r\n"]


def test_get_pos_error(conn, fake):
    """A controller error yields None."""
    fake.queue("Error-2")
    assert conn.get_pos() is None


def test_get_pos_not_connected(controller):
    """Getting position requires a connection."""
    assert controller.get_pos() is None


@pytest.mark.parametrize("direction,cmd", [("F", "F"), ("f", "F"), ("B", "B"), ("b", "B")])
def test_step(conn, fake, direction, cmd):
    """Single steps forward/backward return the new position."""
    fake.queue("Pos:101\r\nDone")
    assert conn.step(direction) == 101
    assert fake.sent == [f"{cmd}\r\n"]
    assert conn.current_position == 101


def test_step_invalid_direction(conn, fake):
    """Directions other than F/B are rejected."""
    assert conn.step("X") is None
    assert not fake.sent


def test_step_controller_error(conn, fake):
    """A controller error yields None."""
    fake.queue("Error-6")
    assert conn.step("F") is None


def test_step_unexpected_reply(conn, fake):
    """A non-position reply yields None."""
    fake.queue("Atten:1.00(dB)\r\nDone")
    assert conn.step("B") is None


def test_step_not_connected(controller):
    """Stepping requires a connection."""
    assert controller.step("F") is None


# --------------------------------------------------------------------------
# Atomic values
# --------------------------------------------------------------------------
def test_get_atomic_value_pos(conn, fake):
    """'pos' item returns an int."""
    fake.queue("Pos:77\r\nDone")
    value = conn.get_atomic_value("pos")
    assert value == 77 and isinstance(value, int)


def test_get_atomic_value_atten(conn, fake):
    """'atten' item returns a float."""
    fake.queue("Atten:3.25(dB)\r\nDone")
    value = conn.get_atomic_value("attenuation")
    assert value == 3.25 and isinstance(value, float)


@pytest.mark.parametrize("item", ["pos", "atten"])
def test_get_atomic_value_failure(conn, fake, item):
    """A failed read yields None."""
    fake.queue("Error-2")
    assert conn.get_atomic_value(item) is None


def test_get_atomic_value_unknown_item(conn, fake):
    """Unknown items yield None without talking to the controller."""
    assert conn.get_atomic_value("temperature") is None
    assert not fake.sent


# --------------------------------------------------------------------------
# Reset and configuration
# --------------------------------------------------------------------------
def test_reset(conn, fake):
    """RST returns the self-test/configuration text."""
    fake.queue("OZ Optics DD-100-MC ready\r\nDone")
    assert conn.reset() == "OZ Optics DD-100-MC ready\r\nDone"
    assert fake.sent == ["RST\r\n"]


def test_reset_error(conn, fake):
    """A controller error yields None."""
    fake.queue("Error-7")
    assert conn.reset() is None


def test_reset_not_connected(controller):
    """Reset requires a connection."""
    assert controller.reset() is None


def test_get_params(conn, fake):
    """CD returns and caches the configuration text."""
    fake.queue("Wavelength 1550nm\r\nDone")
    assert conn.get_params() == "Wavelength 1550nm\r\nDone"
    assert conn.configuration == "Wavelength 1550nm\r\nDone"
    assert fake.sent == ["CD\r\n"]


def test_get_params_error(conn, fake):
    """A controller error yields None and leaves configuration unchanged."""
    fake.queue("Error-2")
    assert conn.get_params() is None
    assert conn.configuration == ""


def test_get_params_not_connected(controller):
    """Reading parameters requires a connection."""
    assert controller.get_params() is None


# --------------------------------------------------------------------------
# Manual mode
# --------------------------------------------------------------------------
def test_run_manually(conn, fake, monkeypatch):
    """Manual mode sends each entered command until a blank line."""
    entries = iter(["S?", "EVA?", ""])
    monkeypatch.setattr("builtins.input", lambda _prompt: next(entries))
    fake.queue("Pos:5\r\nDone", "EVA9\r\nDone")
    conn.run_manually()
    assert fake.sent == ["S?\r\n", "EVA?\r\n"]


def test_run_manually_not_connected(controller, monkeypatch):
    """Manual mode reports send failures and still exits on blank input."""
    entries = iter(["S?", ""])
    monkeypatch.setattr("builtins.input", lambda _prompt: next(entries))
    controller.run_manually()
    assert "Error sending command S?" in controller.status_string


# --------------------------------------------------------------------------
# Timeouts: no 'Done' from the controller must not crash any method
# --------------------------------------------------------------------------
@pytest.mark.parametrize("call,expected", [
    (lambda c: c.home(), False),
    (lambda c: c.set_attenuation(10.0), False),
    (lambda c: c.set_pos(100), False),
    (lambda c: c.step("F"), None),
    (lambda c: c.get_pos(), None),
    (lambda c: c.get_attenuation(), None),
    (lambda c: c.reset(), None),
    (lambda c: c.get_params(), None),
    (lambda c: c.get_atomic_value("pos"), None),
    (lambda c: c.get_atomic_value("atten"), None),
], ids=["home", "set_attenuation", "set_pos", "step", "get_pos",
        "get_attenuation", "reset", "get_params", "atomic_pos", "atomic_atten"])
def test_reply_timeout_returns_failure(conn, fake, call, expected):
    """A reply with no 'Done' is reported as a failure, not an exception."""
    fake.queue("partial")
    assert call(conn) is expected
    assert conn.status < 0


def test_set_attenuation_readback_timeout(conn, fake):
    """A timeout on the A? read-back after a move is a failure."""
    fake.queue("Pos:1000\r\nDone", "partial")
    assert not conn.set_attenuation(36.5)


def test_initialize_home_timeout(fake):
    """Initialization fails cleanly if homing times out."""
    ctrl = OZController(log=False, init_atten=15.0)
    ctrl.socket = fake
    ctrl._set_connected(True)
    fake.queue("partial")
    assert not ctrl.initialize()
    assert not ctrl.is_initialized()
