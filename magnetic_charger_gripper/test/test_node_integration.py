"""The driver node against a fake board on a pseudo-terminal.

Launches scripts/charger_gripper_node.py as a process (SIMULATION=false,
serial interface with status feedback), drives it through ROS lifecycle
transitions, process kills and respawns (as a supervisor's respawn recovery
configures and activates a respawned node), fakes PX4's uXRCE-DDS topics and
a bench interlock (topic_bench_interlock.py), and asserts on every byte the
node writes to the board.

Board protocol (PROTOCOL.md): status frame of 9 bytes
FA | battery(2) | power(2) | charger status | operating mode | gripper | FC
at 1 Hz; command bytes 0x00 OPEN and 0x01 CLOSE.
"""

from __future__ import annotations

import os
import signal
import subprocess
import sys
import tempfile
import threading
import time
from pathlib import Path

import pytest

rclpy = pytest.importorskip("rclpy")

from lifecycle_msgs.srv import ChangeState, GetState  # noqa: E402
from rclpy.executors import SingleThreadedExecutor  # noqa: E402
from rclpy.qos import (  # noqa: E402
    QoSDurabilityPolicy,
    QoSHistoryPolicy,
    QoSProfile,
    QoSReliabilityPolicy,
    qos_profile_sensor_data,
)

from magnetic_charger_gripper_interfaces.msg import BoardLinkStatus, BoardStatus, GripperCommandState  # noqa: E402
from rcl_interfaces.msg import Parameter as ParameterMsg, ParameterType, ParameterValue  # noqa: E402
from rcl_interfaces.srv import SetParameters  # noqa: E402
from magnetic_charger_gripper_interfaces.srv import GripperBenchOpen, GripperCommand  # noqa: E402
from px4_msgs.msg import VehicleLandDetected, VehicleLocalPositionSetpoint, VehicleStatus  # noqa: E402
from rosgraph_msgs.msg import Clock  # noqa: E402
from std_msgs.msg import String  # noqa: E402

PACKAGE = Path(__file__).resolve().parents[1]
TEST_DIR = Path(__file__).resolve().parent
sys.path.insert(0, str(PACKAGE))
from magnetic_charger_gripper.protocol import CLOSE_COMMAND, OPEN_COMMAND, PROTOCOL_VERSION, PROTOCOL_VERSION_2_0  # noqa: E402
from magnetic_charger_gripper.testing import (  # noqa: E402
    CLOSE_CODE,
    OPEN_CODE,
    FakeBoard,
    kill_test_process,
    spawn_test_process,
)

NODE_SCRIPT = PACKAGE / "scripts/charger_gripper_node.py"
INTERLOCK = "topic_bench_interlock:TopicBenchInterlock"
NODE = "/payload/charger_gripper/charger_gripper"
CONFIGURE, CLEANUP, ACTIVATE, DEACTIVATE, ACTIVE_SHUTDOWN = 1, 2, 3, 4, 7


def written_commands(raw: list[int]) -> list[bytes]:
    """The driver's writes split into whole 7-byte frames (skipped) and the
    two-byte commands, which are returned; anything else fails."""
    data, index, commands = bytes(raw), 0, []
    while index < len(data):
        if data[index] == 0xFB:
            index += 7
            continue
        assert data[index:index + 2] in (OPEN_COMMAND, CLOSE_COMMAND), data.hex()
        commands.append(data[index:index + 2])
        index += 2
    assert index == len(data), data.hex()
    return commands
GRIPPER_OPEN, GRIPPER_CLOSED = 0, 1


class Harness:
    def __init__(self, tmp: Path):
        self.tmp = tmp
        self.link = tmp / "charger-gripper"
        self.board = FakeBoard()
        self.link.symlink_to(self.board.slave_path)
        self.boards = [self.board]
        self.process: subprocess.Popen | None = None
        self.logs: list[Path] = []
        self.node = rclpy.create_node("charger_gripper_integration_test")
        # Single-threaded: rclpy's MultiThreadedExecutor held this process's
        # GIL for up to 2 s at a time (measured 2026-12-11: 9 stalls of 0.4-1.9 s
        # in two tests, none single-threaded), freezing the fake board's frames
        # and the fake PX4 while the driver kept judging their ages.
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.node)
        self.spinner = threading.Thread(target=self.executor.spin, daemon=True)
        self.spinner.start()
        self.change_state = self.node.create_client(ChangeState, f"{NODE}/change_state")
        self.gripper = self.node.create_client(GripperCommand, "/payload/charger_gripper/gripper_command")
        self.bench = self.node.create_client(GripperBenchOpen, "/payload/charger_gripper/bench_open")
        latched = QoSProfile(reliability=QoSReliabilityPolicy.RELIABLE,
                             durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
                             history=QoSHistoryPolicy.KEEP_LAST, depth=1)
        self.commanded: list[GripperCommandState] = []
        self.link_status: list[BoardLinkStatus] = []
        self.board_status: list[BoardStatus] = []
        self.extra_params: dict[str, str] = {}
        self.node_params: dict[str, str] = {}
        self.node.create_subscription(GripperCommandState, "/payload/charger_gripper/gripper_commanded",
                                      self.commanded.append, latched)
        self.node.create_subscription(BoardLinkStatus, "/payload/charger_gripper/link_status",
                                      self.link_status.append, latched)
        self.node.create_subscription(BoardStatus, "/payload/charger_gripper/board_status",
                                      self.board_status.append, qos_profile_sensor_data)
        self.status_pub = self.node.create_publisher(VehicleStatus, "/fmu/out/vehicle_status_v1", qos_profile_sensor_data)
        self.land_pub = self.node.create_publisher(VehicleLandDetected, "/fmu/out/vehicle_land_detected", qos_profile_sensor_data)
        self.setpoint_pub = self.node.create_publisher(
            VehicleLocalPositionSetpoint, "/fmu/out/vehicle_local_position_setpoint", qos_profile_sensor_data)
        self.interlock_pub = self.node.create_publisher(String, "/test/bench_interlock", latched)
        self._px4 = "ground"
        self.px4_paused = False  # True: PX4 publishes nothing
        self.interlock = INTERLOCK
        self.clock_pub = self.node.create_publisher(Clock, "/clock", 10)
        self.clock_stop = threading.Event()
        self.node.create_timer(0.05, self._publish_px4)
        self.set_interlock_reason("")

    # ------------------------------------------------------------ fakes
    def start_sim_clock(self, rate: float, start_s: float = 100.0):
        """Publish /clock: simulation time advancing at rate x real time."""
        def run():
            origin = time.monotonic()
            while not self.clock_stop.is_set():
                sim = start_s + rate * (time.monotonic() - origin)
                msg = Clock()
                msg.clock.sec = int(sim)
                msg.clock.nanosec = int((sim % 1.0) * 1e9)
                self.clock_pub.publish(msg)
                time.sleep(0.01)
        threading.Thread(target=run, daemon=True).start()

    @property
    def px4(self) -> str:
        return self._px4

    @px4.setter
    def px4(self, value: str) -> None:
        """The fake PX4's state; like PX4, it publishes a change at once (not
        only on its next periodic sample)."""
        self._px4 = value
        self._publish_px4()

    def _publish_px4(self):
        if self.px4_paused:
            return
        status = VehicleStatus()
        land = VehicleLandDetected()
        setpoint = VehicleLocalPositionSetpoint()
        if self.px4 == "flying":
            status.arming_state = 2
            setpoint.thrust = [0.0, 0.0, -0.8]
            setpoint.acceleration = [0.0, 0.0, -0.5]  # a push: 0.5 m/s^2 up
        else:  # disarmed, landed (on the ground or hanging on the cable)
            status.arming_state = 1
            land.landed = land.maybe_landed = land.ground_contact = True
            setpoint.thrust = [0.0, 0.0, -0.12]
            setpoint.acceleration = [0.0, 0.0, 100.0]
        self.status_pub.publish(status)
        self.land_pub.publish(land)
        self.setpoint_pub.publish(setpoint)

    def set_interlock_reason(self, reason: str):
        """The fake integrator's reason to refuse a bench OPEN ("" allows)."""
        self.interlock_pub.publish(String(data=reason))

    # ---------------------------------------------------------- process
    def start_node(self):
        env = dict(os.environ)
        env["SIMULATION"] = "false"
        env["PYTHONPATH"] = os.pathsep.join([str(PACKAGE), str(TEST_DIR), env.get("PYTHONPATH", "")])
        env["PYTHONUNBUFFERED"] = "1"
        params = {
            "status_feedback": "true",
            "command_interface": "serial",
            "gripper_open_command": "0",
            "gripper_close_command": "1",
            "serial_port": str(self.link),
            "serial_baudrate": "115200",
            "serial_timeout": "0.1",
            "gripper_command_serial_period_ms": "500",
            "status_timer_period_ms": "10",
            "battery_voltage_average_frames": "10",
            "charging_power_average_frames": "10",
            **self.extra_params,
        }
        args = [sys.executable, str(NODE_SCRIPT), "--ros-args"]
        for name, value in params.items():
            args += ["-p", f"/payload/charger_gripper/{name}:={value}"]
        for name, value in self.node_params.items():  # parameters with plain names
            args += ["-p", f"{name}:={value}"]
        if self.interlock:  # rcl refuses an empty "-p name:=" value; the default is ""
            args += ["-p", f"bench_interlock:={self.interlock}"]
        log = self.tmp / f"node_{len(self.logs)}.log"
        self.logs.append(log)
        self.process = spawn_test_process(args, env=env, stdout=log.open("w"), stderr=subprocess.STDOUT)
        # Fresh clients: a client may still be matched with a killed process.
        for client in (self.change_state, self.gripper, self.bench):
            self.node.destroy_client(client)
        self.change_state = self.node.create_client(ChangeState, f"{NODE}/change_state")
        self.gripper = self.node.create_client(GripperCommand, "/payload/charger_gripper/gripper_command")
        self.bench = self.node.create_client(GripperBenchOpen, "/payload/charger_gripper/bench_open")
        get_state = self.node.create_client(GetState, f"{NODE}/get_state")
        deadline = time.monotonic() + 30.0
        answered = False
        while not answered and time.monotonic() < deadline:
            if get_state.wait_for_service(timeout_sec=1.0):
                future = get_state.call_async(GetState.Request())
                until = time.monotonic() + 1.0
                while not future.done() and time.monotonic() < until:
                    time.sleep(0.02)
                answered = future.done() and future.result().current_state.label == "unconfigured"
        self.node.destroy_client(get_state)
        assert answered, self.log_text()
        assert self.change_state.wait_for_service(timeout_sec=20.0), self.log_text()

    def transition(self, transition_id: int, *, expect: bool = True):
        request = ChangeState.Request()
        request.transition.id = transition_id
        future = self.change_state.call_async(request)
        deadline = time.monotonic() + 15.0
        while not future.done() and time.monotonic() < deadline:
            time.sleep(0.02)
        assert future.done(), f"transition {transition_id} timed out\n{self.log_text()}"
        assert future.result().success is expect, f"transition {transition_id}\n{self.log_text()}"

    def kill_node(self, sig=signal.SIGKILL):
        kill_test_process(self.process, sig)
        # Let the old service go away before the respawn.
        time.sleep(0.5)

    def log_text(self) -> str:
        return "\n".join(path.read_text(errors="replace")[-4000:] for path in self.logs if path.exists())

    def call(self, client, request, timeout=10.0):
        assert client.wait_for_service(timeout_sec=10.0)
        future = client.call_async(request)
        deadline = time.monotonic() + timeout
        while not future.done() and time.monotonic() < deadline:
            time.sleep(0.02)
        assert future.done()
        return future.result()

    def gripper_command(self, command: int, *, operator_override: bool = False):
        request = GripperCommand.Request()
        request.gripper_command = command
        if operator_override:  # an operator's explicit Open and Close
            request.operator_override = True
        return self.call(self.gripper, request)

    def bench_open(self, confirmation=GripperBenchOpen.Request.CONFIRMATION):
        request = GripperBenchOpen.Request()
        request.confirmation = confirmation
        request.requested_by = "test@integration"
        return self.call(self.bench, request)

    def wait_link(self, predicate, timeout=8.0) -> BoardLinkStatus:
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if self.link_status and predicate(self.link_status[-1]):
                return self.link_status[-1]
            time.sleep(0.05)
        last = self.link_status[-1] if self.link_status else None
        raise AssertionError(f"link status not reached; last {last}\n{self.log_text()}")

    def set_board_parameters(self, values: dict[str, int]):
        client = self.node.create_client(SetParameters, f"{NODE}/set_parameters")
        try:
            request = SetParameters.Request()
            for name, value in values.items():
                request.parameters.append(ParameterMsg(
                    name=f"/payload/charger_gripper/{name}",
                    value=ParameterValue(type=ParameterType.PARAMETER_INTEGER, integer_value=value)))
            return self.call(client, request).results
        finally:
            self.node.destroy_client(client)

    def wait_commanded(self, predicate, timeout=6.0) -> GripperCommandState:
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if self.commanded and predicate(self.commanded[-1]):
                return self.commanded[-1]
            time.sleep(0.05)
        last = self.commanded[-1] if self.commanded else None
        raise AssertionError(f"commanded state not reached; last {last}\n{self.log_text()}")

    def all_bytes(self) -> list[int]:
        return [byte for board in self.boards for byte in board.bytes_since(0.0)]

    def close(self):
        if self.process is not None:
            kill_test_process(self.process)  # the whole group, even if it has exited
        self.clock_stop.set()
        self.executor.shutdown()
        self.node.destroy_node()
        for board in self.boards:
            board.close()


@pytest.fixture(scope="module")
def ros():
    # The session's own ROS domain (conftest.py).
    rclpy.init()
    yield
    rclpy.shutdown()


@pytest.fixture
def harness(ros):
    with tempfile.TemporaryDirectory() as tmp:
        h = Harness(Path(tmp))
        try:
            yield h
        finally:
            h.close()


def activate(h: Harness):
    h.transition(CONFIGURE)
    h.transition(ACTIVATE)


def test_restarts_and_lifecycle_cycles_while_latched_never_write_open(harness):
    h = harness
    h.px4 = "ground"  # disarmed and landed: hanging on the cable
    h.set_interlock_reason("the state estimate puts the aircraft on the cable")
    h.start_node()
    activate(h)
    time.sleep(1.5)
    assert h.board.raw_since() == [], "wrote before the board's first frame"

    h.board.gripper_status = GRIPPER_CLOSED
    h.wait_commanded(lambda s: s.command == GripperCommandState.COMMAND_CLOSE and s.board_status == GRIPPER_CLOSED)
    time.sleep(2.0)
    assert h.board.bytes_since() and set(h.board.bytes_since()) == {CLOSE_CODE}
    # Every command is the two-byte CLOSE, written whole; nothing else but
    # whole 7-byte parameter frames goes out.
    commands = written_commands(h.board.raw_since())
    assert commands and set(commands) == {CLOSE_COMMAND}
    assert "adopted the board's state as the commanded state: close" in h.log_text()

    # deactivate: nothing more is written
    h.transition(DEACTIVATE)
    mark = time.monotonic()
    time.sleep(1.5)
    assert h.board.bytes_since(mark) == []
    # activate again: only CLOSE, after a fresh frame
    h.transition(ACTIVATE)
    time.sleep(2.5)
    assert set(h.board.bytes_since(mark)) == {CLOSE_CODE}, ([hex(b) for b in h.board.raw_since(mark)], h.log_text()[-3000:])

    # deactivate, cleanup, configure, activate (a parameter cold restart)
    h.transition(DEACTIVATE)
    h.transition(CLEANUP)
    mark = time.monotonic()
    time.sleep(1.0)
    assert h.board.bytes_since(mark) == []
    activate(h)
    time.sleep(2.5)
    assert set(h.board.bytes_since(mark)) == {CLOSE_CODE}, ([hex(b) for b in h.board.raw_since(mark)], h.log_text()[-3000:])

    # a crash (SIGKILL) and a respawn configured and activated as Supervision does
    for sig in (signal.SIGKILL, signal.SIGTERM, signal.SIGINT):
        h.kill_node(sig)
        mark = time.monotonic()
        h.start_node()
        activate(h)
        h.wait_commanded(lambda s: s.command == GripperCommandState.COMMAND_CLOSE)
        time.sleep(1.5)
        assert set(h.board.bytes_since(mark)) <= {CLOSE_CODE}

    # an OPEN request while hanging disarmed is refused
    response = h.gripper_command(GripperCommand.Request.GRIPPER_COMMAND_OPEN)
    assert response.gripper_command_response == GripperCommand.Response.GRIPPER_COMMAND_RESPONSE_REFUSED
    assert "CLOSED" in response.message and "disarmed" in response.message
    state = h.wait_commanded(lambda s: "OPEN refused" in s.last_refusal_reason)
    assert state.command == GripperCommandState.COMMAND_CLOSE

    # the bench override is refused while the integrator's interlock says on the cable
    response = h.bench_open()
    assert response.response == GripperBenchOpen.Response.RESPONSE_REFUSED
    assert "on the cable" in response.message

    # the shutdown transition writes nothing either
    mark = time.monotonic()
    h.transition(ACTIVE_SHUTDOWN)
    h.process.wait(timeout=10.0)
    time.sleep(1.0)
    assert h.board.bytes_since(mark) == [] or set(h.board.bytes_since(mark)) == {CLOSE_CODE}
    assert OPEN_CODE not in h.all_bytes(), h.log_text()


def test_open_gate_through_the_service(harness):
    h = harness
    h.px4 = "ground"
    h.start_node()
    activate(h)
    h.board.gripper_status = GRIPPER_CLOSED
    h.wait_commanded(lambda s: s.command == GripperCommandState.COMMAND_CLOSE and s.board_status == GRIPPER_CLOSED)

    # PX4's 50-100 Hz thrust setpoint is not subscribed while nothing needs it.
    setpoint_topic = "/fmu/out/vehicle_local_position_setpoint"
    assert h.node.count_subscribers(setpoint_topic) == 0

    refused = h.gripper_command(GripperCommand.Request.GRIPPER_COMMAND_OPEN)
    assert refused.gripper_command_response == GripperCommand.Response.GRIPPER_COMMAND_RESPONSE_REFUSED
    time.sleep(1.0)
    assert OPEN_CODE not in h.all_bytes()

    # Leave Cable: armed, pushing, PX4 airborne: OPEN accepted and written.
    h.px4 = "flying"
    time.sleep(0.5)
    mark = time.monotonic()
    accepted = h.gripper_command(GripperCommand.Request.GRIPPER_COMMAND_OPEN)
    assert accepted.gripper_command_response == GripperCommand.Response.GRIPPER_COMMAND_RESPONSE_SUCCESS, accepted.message
    time.sleep(0.3)
    assert OPEN_CODE in h.board.bytes_since(mark)
    # While the board has not confirmed OPEN, the node follows PX4's thrust.
    assert h.node.count_subscribers(setpoint_topic) >= 1
    h.board.gripper_status = GRIPPER_OPEN
    h.wait_commanded(lambda s: s.command == GripperCommandState.COMMAND_OPEN and s.board_status == GRIPPER_OPEN)
    # Confirmed: the subscription goes away after its linger time.
    deadline = time.monotonic() + 10.0
    while h.node.count_subscribers(setpoint_topic) and time.monotonic() < deadline:
        time.sleep(0.2)
    assert h.node.count_subscribers(setpoint_topic) == 0

    # CLOSE (arm) is always accepted. (A resend of the commanded OPEN may
    # still go out between the mark and the service call; from the response
    # on, only CLOSE.)
    closed = h.gripper_command(GripperCommand.Request.GRIPPER_COMMAND_CLOSE)
    mark = time.monotonic()
    assert closed.gripper_command_response == GripperCommand.Response.GRIPPER_COMMAND_RESPONSE_SUCCESS
    time.sleep(1.2)
    assert set(h.board.bytes_since(mark)) == {CLOSE_CODE}
    h.wait_commanded(lambda s: s.command == GripperCommandState.COMMAND_CLOSE and s.board_status == GRIPPER_OPEN)

    # On the ground with the board reporting OPEN, OPEN (disarm the magnet) is allowed.
    h.px4 = "ground"
    time.sleep(0.5)
    again = h.gripper_command(GripperCommand.Request.GRIPPER_COMMAND_OPEN)
    assert again.gripper_command_response == GripperCommand.Response.GRIPPER_COMMAND_RESPONSE_SUCCESS


def test_open_withdrawn_when_px4_lands_before_the_board_releases(harness):
    h = harness
    h.px4 = "ground"
    h.start_node()
    activate(h)
    h.board.gripper_status = GRIPPER_CLOSED
    h.wait_commanded(lambda s: s.board_status == GRIPPER_CLOSED)
    h.px4 = "flying"
    time.sleep(0.5)

    # The push fails the moment the OPEN reaches the board: disarmed, the
    # board still CLOSED. (Switching only after the service response arrived
    # let the node's 500 ms resend go out while PX4 correctly still reported
    # flight whenever the response took longer than a command period: a third
    # OPEN, 2026-12-10.)
    asked = time.monotonic()

    def land_on_open(byte):
        if OPEN_CODE in h.board.bytes_since(asked):
            h.px4 = "ground"
    h.board.on_received = land_on_open
    assert h.gripper_command(GripperCommand.Request.GRIPPER_COMMAND_OPEN).gripper_command_response == 0
    state = h.wait_commanded(lambda s: "withdrawn" in s.last_refusal_reason)
    assert state.command == GripperCommandState.COMMAND_CLOSE
    mark = time.monotonic()
    time.sleep(2.0)
    assert set(h.board.bytes_since(mark)) == {CLOSE_CODE}, ([hex(b) for b in h.board.raw_since(mark)], h.log_text()[-3000:])
    assert h.all_bytes().count(OPEN_CODE) <= 2  # the accepted write (and at most one resend in flight)


def test_a_second_open_is_judged_on_a_fresh_px4_sample_not_the_last_decisions(harness):
    """N61 in SIM: an OPEN refused on the thrust setpoint left over from the
    previous OPEN decision (119 s old) while the board had reported OPEN in a
    single, unconfirmed frame. The gate must take a fresh sample (or wait,
    bounded, for one) whenever the board has not confirmed OPEN."""
    h = harness
    h.px4 = "flying"
    h.start_node()
    activate(h)
    h.board.gripper_status = GRIPPER_CLOSED
    h.wait_commanded(lambda s: s.command == GripperCommandState.COMMAND_CLOSE and s.board_status == GRIPPER_CLOSED)
    setpoint_topic = "/fmu/out/vehicle_local_position_setpoint"
    # The first OPEN decision: a fresh setpoint, accepted; the board confirms.
    first = h.gripper_command(GripperCommand.Request.GRIPPER_COMMAND_OPEN)
    assert first.gripper_command_response == GripperCommand.Response.GRIPPER_COMMAND_RESPONSE_SUCCESS, first.message
    h.board.gripper_status = GRIPPER_OPEN
    h.wait_commanded(lambda s: s.command == GripperCommandState.COMMAND_OPEN and s.board_status == GRIPPER_OPEN)
    # The setpoint subscription goes away: its last sample is left behind and goes stale.
    deadline = time.monotonic() + 12.0
    while h.node.count_subscribers(setpoint_topic) and time.monotonic() < deadline:
        time.sleep(0.2)
    assert h.node.count_subscribers(setpoint_topic) == 0
    assert h.gripper_command(GripperCommand.Request.GRIPPER_COMMAND_CLOSE).gripper_command_response == 0
    h.board.gripper_status = GRIPPER_CLOSED
    h.wait_commanded(lambda s: s.command == GripperCommandState.COMMAND_CLOSE and s.board_status == GRIPPER_CLOSED)
    time.sleep(1.5)  # older than the gate's 1 s setpoint age

    # The board reports OPEN in one frame (unconfirmed) and PX4 flies with
    # thrust: the second OPEN must be judged on a fresh setpoint and accepted.
    h.commanded.clear()
    h.board.gripper_status = GRIPPER_OPEN
    h.wait_commanded(lambda s: s.board_status == GRIPPER_OPEN, timeout=5.0)
    second = h.gripper_command(GripperCommand.Request.GRIPPER_COMMAND_OPEN)
    assert second.gripper_command_response == GripperCommand.Response.GRIPPER_COMMAND_RESPONSE_SUCCESS, second.message
    assert "old" not in second.message


def test_an_open_waits_bounded_for_fresh_px4_samples_instead_of_refusing_stale_ones(harness):
    """Every PX4 gate input (status, land detector, thrust setpoint) stale:
    the OPEN waits for fresh samples (at most 2 s) and is decided on them; with
    PX4 silent it is refused after the wait, naming the stale input."""
    h = harness
    h.px4 = "flying"
    h.start_node()
    activate(h)
    h.board.gripper_status = GRIPPER_CLOSED
    h.wait_commanded(lambda s: s.command == GripperCommandState.COMMAND_CLOSE and s.board_status == GRIPPER_CLOSED)
    h.px4_paused = True
    time.sleep(3.0)  # every PX4 sample older than its gate age (2.5 s; setpoint 1 s)

    resumed = []

    def resume():
        time.sleep(0.6)
        resumed.append(time.monotonic())
        h.px4_paused = False
    threading.Thread(target=resume, daemon=True).start()
    asked = time.monotonic()
    accepted = h.gripper_command(GripperCommand.Request.GRIPPER_COMMAND_OPEN)
    took = time.monotonic() - asked
    assert accepted.gripper_command_response == GripperCommand.Response.GRIPPER_COMMAND_RESPONSE_SUCCESS, accepted.message
    assert resumed and took < 4.0, took

    # PX4 silent through the whole wait: refused, bounded, naming the stale sample.
    assert h.gripper_command(GripperCommand.Request.GRIPPER_COMMAND_CLOSE).gripper_command_response == 0
    time.sleep(0.5)
    h.px4_paused = True
    time.sleep(3.0)
    asked = time.monotonic()
    refused = h.gripper_command(GripperCommand.Request.GRIPPER_COMMAND_OPEN)
    took = time.monotonic() - asked
    assert refused.gripper_command_response == GripperCommand.Response.GRIPPER_COMMAND_RESPONSE_REFUSED
    assert "old" in refused.message, refused.message
    assert took < 5.0, took
    h.px4_paused = False


def test_bench_override(harness):
    h = harness
    h.px4 = "ground"
    h.start_node()
    activate(h)
    h.board.gripper_status = GRIPPER_CLOSED  # a test conductor latched by hand
    h.wait_commanded(lambda s: s.board_status == GRIPPER_CLOSED)
    time.sleep(1.0)

    assert h.bench_open("yes").response == GripperBenchOpen.Response.RESPONSE_REFUSED
    h.set_interlock_reason("the cable mission mode cable_charging is active")
    time.sleep(0.5)
    refused = h.bench_open()
    assert refused.response == GripperBenchOpen.Response.RESPONSE_REFUSED and "cable_charging" in refused.message
    assert refused.message.startswith("bench OPEN refused: ")
    h.set_interlock_reason("the state estimate puts the aircraft on the cable")
    time.sleep(0.5)
    refused = h.bench_open()
    assert refused.response == GripperBenchOpen.Response.RESPONSE_REFUSED and "on the cable" in refused.message
    assert OPEN_CODE not in h.all_bytes()

    h.set_interlock_reason("")
    time.sleep(0.5)
    mark = time.monotonic()
    accepted = h.bench_open()
    assert accepted.response == GripperBenchOpen.Response.RESPONSE_SUCCESS, accepted.message
    time.sleep(0.3)
    assert OPEN_CODE in h.board.bytes_since(mark)
    h.board.gripper_status = GRIPPER_OPEN
    h.wait_commanded(lambda s: s.command == GripperCommandState.COMMAND_OPEN and s.board_status == GRIPPER_OPEN)
    assert "BENCH OVERRIDE" in h.log_text()


def test_with_sim_time_and_no_clock_the_link_runs_on_wall_time(harness):
    """SIM: the node runs with use_sim_time, and /clock may come up only after
    it is active. The link must not wait for it (the board does not), and the
    silence check must not reopen the port (2026-12-10)."""
    h = harness
    h.node_params["use_sim_time"] = "true"
    h.board.gripper_status = GRIPPER_OPEN
    h.start_node()
    activate(h)
    opened = time.monotonic()
    # Without /clock a ROS-time timer never fires: the link would never be up.
    h.wait_link(lambda s: s.link_state == BoardLinkStatus.LINK_OK, timeout=8.0)
    h.wait_link(lambda s: s.parameter_state == BoardLinkStatus.PARAMETERS_IN_SYNC, timeout=6.0)
    h.board.gripper_status = GRIPPER_CLOSED
    h.wait_commanded(lambda s: s.board_status == GRIPPER_CLOSED, timeout=6.0)
    time.sleep(max(0.0, 7.0 - (time.monotonic() - opened)))  # past the 5 s silence check
    log = h.log_text()
    assert "link lost" not in log and "reopened" not in log, log
    assert "negative time" not in log and "Error" not in log, log
    assert h.link_status[-1].link_state == BoardLinkStatus.LINK_OK


def test_px4_sample_ages_are_measured_in_simulation_time(harness):
    """SIM under load: the simulation (and PX4 with it) runs at 0.3 x real
    time, so PX4's samples arrive 3 x further apart in wall time. Their ages
    are judged in simulation time (the node's ROS clock): a sample 2.8 s old
    in wall time is 0.84 s old in the simulation, fresh (2026-12-10:
    "bench OPEN refused: PX4 land detector sample is 2.6 s old")."""
    h = harness
    h.start_sim_clock(rate=0.3)
    h.node_params["use_sim_time"] = "true"
    h.px4 = "ground"
    h.board.gripper_status = GRIPPER_CLOSED  # a test conductor latched by hand
    h.start_node()
    activate(h)
    h.wait_commanded(lambda s: s.board_status == GRIPPER_CLOSED)
    time.sleep(1.0)
    h.px4_paused = True
    time.sleep(2.8)  # > PX4_LAND_MAX_AGE_S in wall time, 0.84 s of simulation
    accepted = h.bench_open()
    assert accepted.response == GripperBenchOpen.Response.RESPONSE_SUCCESS, accepted.message
    # Stale in simulation time too: refused.
    h.board.gripper_status = GRIPPER_CLOSED
    time.sleep(9.0)  # 2.7 s of simulation
    refused = h.bench_open()
    assert refused.response == GripperBenchOpen.Response.RESPONSE_REFUSED
    assert "s old" in refused.message, refused.message


def test_serial_loss_and_reconnect(harness):
    h = harness
    h.px4 = "ground"
    h.start_node()
    activate(h)
    h.board.gripper_status = GRIPPER_CLOSED
    h.wait_commanded(lambda s: s.board_status == GRIPPER_CLOSED)
    time.sleep(1.0)
    assert set(h.board.bytes_since()) == {CLOSE_CODE}

    # The adapter disappears and comes back as a new device behind the same link.
    h.board.close()
    replacement = FakeBoard()
    h.boards.append(replacement)
    h.link.unlink()
    h.link.symlink_to(replacement.slave_path)
    time.sleep(8.0)  # write error or silence -> reopen; no frame yet
    assert replacement.raw_since() == [], "wrote to the reopened port before a frame"
    assert h.process.poll() is None, h.log_text()
    replacement.gripper_status = GRIPPER_CLOSED
    time.sleep(2.5)
    assert replacement.bytes_since() and set(replacement.bytes_since()) == {CLOSE_CODE}
    assert OPEN_CODE not in h.all_bytes()
    log = h.log_text()
    assert "link lost" in log and "serial port reopened" in log, log


def test_the_guis_operator_override_opens_on_the_cable_and_is_not_withdrawn(harness):
    h = harness
    h.px4 = "ground"  # disarmed and landed: hanging on the cable
    h.set_interlock_reason("the cable mission mode cable_charging is active")
    h.start_node()
    activate(h)
    h.board.gripper_status = GRIPPER_CLOSED
    h.wait_commanded(lambda s: s.command == GripperCommandState.COMMAND_CLOSE and s.board_status == GRIPPER_CLOSED)
    time.sleep(1.0)

    # Without the override (automated callers): refused.
    refused = h.gripper_command(GripperCommand.Request.GRIPPER_COMMAND_OPEN)
    assert refused.gripper_command_response == GripperCommand.Response.GRIPPER_COMMAND_RESPONSE_REFUSED
    assert OPEN_CODE not in h.all_bytes()

    # The operator's Open: accepted and written, with a WARN naming what it overrode.
    mark = time.monotonic()
    accepted = h.gripper_command(GripperCommand.Request.GRIPPER_COMMAND_OPEN, operator_override=True)
    after = time.monotonic()
    assert accepted.gripper_command_response == GripperCommand.Response.GRIPPER_COMMAND_RESPONSE_SUCCESS, accepted.message
    assert "operator override" in accepted.message and "CLOSED (latched)" in accepted.message
    assert "disarmed" in accepted.message
    time.sleep(0.3)
    assert OPEN_CODE in h.board.bytes_since(mark)
    h.wait_commanded(lambda s: s.command == GripperCommandState.COMMAND_OPEN)
    log = h.log_text()
    assert "OPERATOR OVERRIDE" in log and "the board reports the gripper CLOSED (latched)" in log, log
    # The board keeps reporting CLOSED and PX4 disarmed: the OPEN is resent, never withdrawn.
    time.sleep(4.0)
    assert set(h.board.bytes_since(after)) == {OPEN_CODE}
    assert set(written_commands(h.board.raw_since(after))) == {OPEN_COMMAND}
    assert h.commanded[-1].command == GripperCommandState.COMMAND_OPEN
    assert "withdrawn" not in h.commanded[-1].last_refusal_reason
    assert "withdrawn" not in h.log_text()
    # Nothing follows PX4's thrust for it: the setpoint subscription the
    # refused (gated) OPEN took goes away after its linger time.
    deadline = time.monotonic() + 10.0
    while h.node.count_subscribers("/fmu/out/vehicle_local_position_setpoint") and time.monotonic() < deadline:
        time.sleep(0.2)
    assert h.node.count_subscribers("/fmu/out/vehicle_local_position_setpoint") == 0
    assert h.commanded[-1].command == GripperCommandState.COMMAND_OPEN

    # An automated (or the operator's) CLOSE ends it.
    closed = h.gripper_command(GripperCommand.Request.GRIPPER_COMMAND_CLOSE)
    after = time.monotonic()
    assert closed.gripper_command_response == GripperCommand.Response.GRIPPER_COMMAND_RESPONSE_SUCCESS
    time.sleep(1.2)
    assert set(h.board.bytes_since(after)) == {CLOSE_CODE}
    h.wait_commanded(lambda s: s.command == GripperCommandState.COMMAND_CLOSE)
    assert h.gripper_command(GripperCommand.Request.GRIPPER_COMMAND_OPEN).gripper_command_response == \
        GripperCommand.Response.GRIPPER_COMMAND_RESPONSE_REFUSED


def test_a_restart_after_an_operator_open_adopts_the_board_and_never_writes_open(harness):
    h = harness
    h.px4 = "ground"
    h.start_node()
    activate(h)
    h.board.gripper_status = GRIPPER_CLOSED
    h.wait_commanded(lambda s: s.board_status == GRIPPER_CLOSED)
    assert h.gripper_command(GripperCommand.Request.GRIPPER_COMMAND_OPEN, operator_override=True) \
        .gripper_command_response == GripperCommand.Response.GRIPPER_COMMAND_RESPONSE_SUCCESS
    # The board did not release (still CLOSED); the node is restarted.
    h.kill_node(signal.SIGKILL)
    mark = time.monotonic()
    h.start_node()
    activate(h)
    h.wait_commanded(lambda s: s.command == GripperCommandState.COMMAND_CLOSE and s.board_status == GRIPPER_CLOSED)
    time.sleep(2.0)
    assert h.board.bytes_since(mark) and set(h.board.bytes_since(mark)) == {CLOSE_CODE}
    assert "adopted the board's state as the commanded state: close" in h.log_text()


def test_without_an_interlock_the_bench_override_needs_only_px4_and_the_latch_history(harness):
    h = harness
    h.px4 = "ground"
    h.interlock = ""
    h.set_interlock_reason("ignored: no interlock is configured")
    h.start_node()
    activate(h)
    h.board.gripper_status = GRIPPER_CLOSED
    h.wait_commanded(lambda s: s.board_status == GRIPPER_CLOSED)
    time.sleep(1.0)
    accepted = h.bench_open()
    assert accepted.response == GripperBenchOpen.Response.RESPONSE_SUCCESS, accepted.message


def test_an_interlock_that_cannot_be_loaded_fails_the_configure_transition(harness):
    h = harness
    h.interlock = "no_such_module_anywhere:Interlock"
    h.start_node()
    h.transition(CONFIGURE, expect=False)
    assert "cannot load the bench interlock" in h.log_text()
    # The port was never opened: nothing reached the (silent) board.
    time.sleep(1.0)
    assert h.board.raw_since() == []


# ------------------------------------------------------- protocol v2 parameters

HIGH, LOW, POWER = (
    "board_threshold_high_mode3_mode1", "board_threshold_low_mode3_mode1", "board_charger_power_threshold")


def test_parameters_are_written_while_closed_verified_and_resent_after_a_restart(harness):
    """Protocol 2.1: no frame, nor any part of one, is an OPEN, so the
    parameters go out while the board reports the gripper CLOSED too."""
    h = harness
    h.extra_params = {HIGH: "1960", LOW: "1950", POWER: "80"}
    h.start_node()
    activate(h)
    h.board.gripper_status = GRIPPER_CLOSED  # latched
    state = h.wait_link(lambda s: s.parameter_state == BoardLinkStatus.PARAMETERS_IN_SYNC)
    assert h.board.parameters.values == {1: 1960, 2: 1950, 3: 80}
    assert (state.effective_threshold_high, state.effective_threshold_low,
            state.effective_charger_power_threshold) == (1960, 1950, 80)
    # LOW was lowered before HIGH: every frame kept LOW <= HIGH (the board accepted every set).
    sets = [frame for frame in h.board.frames_since() if frame[1] == 1]
    # (A frame retried after a slow ack appears twice in a row.)
    order = [frame[2] for frame in sets]
    assert [pid for k, pid in enumerate(order) if k == 0 or order[k - 1] != pid] == [2, 1, 3], order
    assert all(len(frame) == 7 for frame in h.board.frames_since())
    h.wait_link(lambda s: not s.defaults_in_effect)
    assert h.board_status and h.board_status[-1].protocol_version == PROTOCOL_VERSION
    assert OPEN_CODE not in h.all_bytes()
    assert h.commanded[-1].command == GripperCommandState.COMMAND_CLOSE

    # A power cycle of the board while latched: counter back to 0, defaults
    # in force; the driver writes its values again at once.
    h.board.restart()
    h.wait_link(lambda s: s.board_restarts >= 1 or s.parameter_syncs_completed >= 2)
    h.wait_link(lambda s: s.parameter_syncs_completed >= 2 and s.parameter_state == BoardLinkStatus.PARAMETERS_IN_SYNC)
    assert h.board.parameters.values == {1: 1960, 2: 1950, 3: 80}
    assert "writing the board's parameters" in h.log_text()
    assert OPEN_CODE not in h.all_bytes()


def test_a_live_change_is_written_at_once_and_invalid_values_are_refused(harness):
    h = harness
    h.start_node()
    activate(h)
    h.board.gripper_status = GRIPPER_OPEN
    h.wait_link(lambda s: s.parameter_state == BoardLinkStatus.PARAMETERS_IN_SYNC)
    results = h.set_board_parameters({POWER: 120})
    assert results[0].successful
    h.wait_link(lambda s: s.effective_charger_power_threshold == 120)
    assert h.board.parameters.values[3] == 120
    # LOW above HIGH and out-of-range values are refused before anything is written.
    frames = len(h.board.frames_since())
    assert not h.set_board_parameters({LOW: 2130})[0].successful
    assert not h.set_board_parameters({POWER: 5})[0].successful
    assert not h.set_board_parameters({HIGH: 1947})[0].successful
    time.sleep(1.0)
    assert len(h.board.frames_since()) == frames
    # Moving both thresholds across the current values at once keeps LOW <= HIGH.
    results = h.set_board_parameters({HIGH: 2148, LOW: 2148})
    assert all(result.successful for result in results)
    h.wait_link(lambda s: (s.effective_threshold_high, s.effective_threshold_low) == (2148, 2148))


def test_a_silent_board_parameter_path_degrades_but_never_blocks_open_or_close(harness):
    h = harness
    h.board.drop_acks = True
    h.start_node()
    activate(h)
    h.board.gripper_status = GRIPPER_OPEN
    state = h.wait_link(lambda s: s.parameter_state == BoardLinkStatus.PARAMETERS_DEGRADED, timeout=15.0)
    assert "no ack" in state.parameter_message
    mark = time.monotonic()
    response = h.gripper_command(GripperCommand.Request.GRIPPER_COMMAND_CLOSE)
    assert response.gripper_command_response == GripperCommand.Response.GRIPPER_COMMAND_RESPONSE_SUCCESS
    time.sleep(0.3)
    assert CLOSE_CODE in h.board.bytes_since(mark)
    # The board answers again: the backoff retry puts the values in force.
    h.board.drop_acks = False
    h.wait_link(lambda s: s.parameter_state == BoardLinkStatus.PARAMETERS_IN_SYNC, timeout=20.0)


def test_a_v1_board_is_refused_and_never_written_to(harness):
    h = harness
    h.board.close()
    h.board = FakeBoard(protocol=1)
    h.boards.append(h.board)
    h.link.unlink()
    h.link.symlink_to(h.board.slave_path)
    h.start_node()
    activate(h)
    h.board.gripper_status = GRIPPER_CLOSED
    state = h.wait_link(lambda s: s.link_state == BoardLinkStatus.LINK_VERSION_MISMATCH)
    assert "protocol v1" in state.link_message
    response = h.gripper_command(GripperCommand.Request.GRIPPER_COMMAND_CLOSE)
    assert response.gripper_command_response == GripperCommand.Response.GRIPPER_COMMAND_RESPONSE_ERROR
    assert "protocol v1" in response.message
    time.sleep(1.5)
    assert h.board.raw_since() == []
    assert "protocol v1" in h.log_text()


def test_a_firmware_2_0_board_is_refused_and_never_written_to(harness):
    """A protocol 2.0 board takes single-byte commands, which a frame that lost
    its start byte could trigger: it is reported and never written to."""
    h = harness
    h.board.close()
    h.board = FakeBoard(protocol=PROTOCOL_VERSION_2_0)
    h.boards.append(h.board)
    h.link.unlink()
    h.link.symlink_to(h.board.slave_path)
    h.start_node()
    activate(h)
    h.board.gripper_status = GRIPPER_OPEN
    state = h.wait_link(lambda s: s.link_state == BoardLinkStatus.LINK_VERSION_MISMATCH)
    assert "firmware 2.0" in state.link_message and "flash firmware 2.1" in state.link_message, state.link_message
    response = h.gripper_command(GripperCommand.Request.GRIPPER_COMMAND_CLOSE)
    assert response.gripper_command_response == GripperCommand.Response.GRIPPER_COMMAND_RESPONSE_ERROR
    assert "firmware 2.0" in response.message
    time.sleep(1.5)
    assert h.board.raw_since() == [] and h.board.frames_since() == []
    assert "firmware 2.0" in h.log_text()
