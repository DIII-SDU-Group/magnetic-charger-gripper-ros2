"""The simulated board with the real driver against a fake Gazebo latch.

Runs sim_charger_gripper_board (protocol 2.1 on a pseudo-terminal) and the
driver (magnetic_charger_gripper charger_gripper_node.py) on the board's link,
with a fake Gazebo latch (gz-transport publishers and subscribers only, no
Gazebo server) in a gz partition and ROS domain of their own, and fakes PX4.
"""

import os
import signal
import subprocess
import tempfile
import threading
import time
import uuid
from pathlib import Path

import pytest

rclpy = pytest.importorskip("rclpy")
gz_transport = pytest.importorskip("gz.transport13")
from gz.msgs10.stringmsg_pb2 import StringMsg  # noqa: E402
from ament_index_python.packages import get_package_prefix  # noqa: E402
from lifecycle_msgs.msg import Transition  # noqa: E402
from lifecycle_msgs.srv import ChangeState, GetState  # noqa: E402
from rcl_interfaces.msg import Parameter as ParameterMsg, ParameterType, ParameterValue  # noqa: E402
from rcl_interfaces.srv import SetParameters  # noqa: E402
from rclpy.executors import SingleThreadedExecutor  # noqa: E402
from rclpy.qos import (  # noqa: E402
    QoSDurabilityPolicy,
    QoSHistoryPolicy,
    QoSProfile,
    QoSReliabilityPolicy,
    qos_profile_sensor_data,
)
from std_msgs.msg import String  # noqa: E402
from magnetic_charger_gripper_interfaces.msg import BoardLinkStatus, GripperCommandState, GripperStatus  # noqa: E402
from magnetic_charger_gripper_interfaces.srv import GripperCommand  # noqa: E402
from magnetic_charger_gripper.testing import kill_test_process, spawn_test_process  # noqa: E402
from px4_msgs.msg import VehicleLandDetected, VehicleLocalPositionSetpoint, VehicleStatus  # noqa: E402

DRIVER = "/payload/charger_gripper/charger_gripper"
LEASE_S = 20.0  # Fast DDS's default participant lease: how long a killed node's entries can stay
BOARD = "/payload/charger_gripper/sim_board"
LATCHED = QoSProfile(reliability=QoSReliabilityPolicy.RELIABLE, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
                     history=QoSHistoryPolicy.KEEP_LAST, depth=1)


class FakeLatch:
    """The Gazebo latch: armed by "armed", latched on a conductor while armed
    and ``conductor`` is True, released by "open"."""

    def __init__(self):
        self.node = gz_transport.Node()
        self.commands = []
        self.armed = False
        self.conductor = True
        self.publisher = self.node.advertise("/sim/charger_gripper/state", StringMsg)
        self.node.subscribe(StringMsg, "/sim/charger_gripper/command", self._on_command)
        self.closed = False
        threading.Thread(target=self._run, daemon=True).start()

    @property
    def latched(self):
        return self.armed and self.conductor

    def _on_command(self, msg):
        self.commands.append((time.monotonic(), msg.data))
        if msg.data == "open":
            self.armed = False
        elif msg.data == "armed":
            self.armed = True

    def _run(self):
        while not self.closed:
            msg = StringMsg()
            msg.data = (f"armed={int(self.armed)};triggered={int(self.latched)};"
                        f"latched={int(self.latched)};conductor=test_conductor")
            self.publisher.publish(msg)
            time.sleep(0.05)

    def since(self, mark=0.0):
        return [command for when, command in self.commands if when >= mark]


class Harness:
    def __init__(self, tmp: Path):
        self.tmp = tmp
        self.link = tmp / "board"
        self.latch = FakeLatch()
        self.node = rclpy.create_node("sim_board_test")
        # Single-threaded: rclpy's MultiThreadedExecutor held this process's
        # GIL for seconds at a time, freezing the fake PX4 and the fake latch.
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.node)
        threading.Thread(target=self.executor.spin, daemon=True).start()
        self._px4 = "ground"
        self.commanded, self.status, self.link_status = [], [], []
        self.node.create_subscription(GripperCommandState, "/payload/charger_gripper/gripper_commanded",
                                      self.commanded.append, LATCHED)
        self.node.create_subscription(GripperStatus, "/payload/charger_gripper/gripper_status",
                                      self.status.append, qos_profile_sensor_data)
        self.node.create_subscription(BoardLinkStatus, "/payload/charger_gripper/link_status",
                                      self.link_status.append, LATCHED)
        self.board_state = []
        self.node.create_subscription(String, f"{BOARD}/state", self.board_state.append, 10)
        self.status_pub = self.node.create_publisher(VehicleStatus, "/fmu/out/vehicle_status_v1", qos_profile_sensor_data)
        self.land_pub = self.node.create_publisher(VehicleLandDetected, "/fmu/out/vehicle_land_detected", qos_profile_sensor_data)
        self.setpoint_pub = self.node.create_publisher(
            VehicleLocalPositionSetpoint, "/fmu/out/vehicle_local_position_setpoint", qos_profile_sensor_data)
        self.node.create_timer(0.05, self._publish_px4)
        self.board = self.driver = None
        self.outputs = {}

    @property
    def px4(self) -> str:
        return self._px4

    @px4.setter
    def px4(self, value: str) -> None:
        """The fake PX4's state; like PX4, it publishes a change at once."""
        self._px4 = value
        self._publish_px4()

    def _publish_px4(self):
        status, land, setpoint = VehicleStatus(), VehicleLandDetected(), VehicleLocalPositionSetpoint()
        if self.px4 == "flying":
            status.arming_state = 2
            setpoint.thrust = [0.0, 0.0, -0.8]
            setpoint.acceleration = [0.0, 0.0, -0.5]
        else:
            status.arming_state = 1
            land.landed = land.maybe_landed = land.ground_contact = True
            setpoint.thrust = [0.0, 0.0, -0.12]
            setpoint.acceleration = [0.0, 0.0, 100.0]
        self.status_pub.publish(status)
        self.land_pub.publish(land)
        self.setpoint_pub.publish(setpoint)

    def _spawn(self, name, args, extra_env=None):
        output = []
        env = dict(os.environ, PYTHONUNBUFFERED="1", **(extra_env or {}))
        process = spawn_test_process(args, env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        threading.Thread(target=lambda: output.extend(process.stdout), daemon=True).start()
        self.outputs[name] = output
        return process

    def start_board(self, fault=""):
        executable = os.path.join(get_package_prefix("magnetic_charger_gripper_sim"), "lib",
                                  "magnetic_charger_gripper_sim", "sim_charger_gripper_board")
        args = [executable, "--ros-args", "-p", f"serial_link:={self.link}"]
        if fault:
            args += ["-p", f"fault_false_latch:={fault}"]
        self.board = self._spawn("board", args)
        deadline = time.monotonic() + 15.0
        while not self.link.exists() and time.monotonic() < deadline:
            time.sleep(0.1)
        assert self.link.exists(), self.log("board")

    def start_driver(self):
        executable = os.path.join(get_package_prefix("magnetic_charger_gripper"), "lib",
                                  "magnetic_charger_gripper", "charger_gripper_node.py")
        args = ["python3", executable, "--ros-args",
                "-p", f"/payload/charger_gripper/serial_port:={self.link}",
                "-p", "/payload/charger_gripper/battery_voltage_average_frames:=1",
                "-p", "/payload/charger_gripper/charging_power_average_frames:=1"]
        self.driver = self._spawn("driver", args, {"SIMULATION": "false"})
        # Until the new process answers (a killed one's service may linger).
        get_state = self.node.create_client(GetState, f"{DRIVER}/get_state")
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
        assert answered, (f"the driver did not come up (process exit code {self.driver.poll()}):\n"
                          + self.log("driver"))
        change = self.node.create_client(ChangeState, f"{DRIVER}/change_state")
        for transition in (Transition.TRANSITION_CONFIGURE, Transition.TRANSITION_ACTIVATE):
            request = ChangeState.Request()
            request.transition = Transition(id=transition)
            assert self.call(change, request).success, self.log("driver")
        self.node.destroy_client(change)

    def call(self, client, request, timeout=10.0):
        assert client.wait_for_service(timeout_sec=20.0)
        future = client.call_async(request)
        deadline = time.monotonic() + timeout
        while not future.done() and time.monotonic() < deadline:
            time.sleep(0.02)
        assert future.done(), self.log("driver")
        return future.result()

    def command(self, open_, *, operator_override=False):
        client = self.node.create_client(GripperCommand, "/payload/charger_gripper/gripper_command")
        request = GripperCommand.Request()
        request.gripper_command = 0 if open_ else 1
        request.operator_override = operator_override
        try:
            return self.call(client, request)
        finally:
            self.node.destroy_client(client)

    def latch_command(self, command: str, mark: float = 0.0, timeout: float = 5.0) -> bool:
        """The fake Gazebo latch received ``command`` since ``mark`` (waits)."""
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if command in self.latch.since(mark):
                return True
            time.sleep(0.05)
        return command in self.latch.since(mark)

    def wait(self, what, predicate, timeout=10.0):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if what and predicate(what[-1]):
                return what[-1]
            time.sleep(0.05)
        raise AssertionError(f"not reached; last {what[-1:]}\n{self.log('driver')}\n{self.log('board')}")

    def wait_gone(self, fqn):
        """A killed process never says goodbye: its node and services stay in
        the graph until its DDS participant's lease ends (19.8 s measured with
        Fast DDS). A restart meanwhile meets the dead get_state server beside
        the new one, and reaching the new node then takes longer, under load
        past start_driver's deadline; so a restart waits until it is gone."""
        def in_graph():
            return any(f"{namespace.rstrip('/')}/{name}" == fqn
                       for name, namespace in self.node.get_node_names_and_namespaces())
        deadline = time.monotonic() + LEASE_S + 10.0
        while time.monotonic() < deadline and in_graph():
            time.sleep(0.2)
        assert not in_graph(), f"{fqn} still in the graph {LEASE_S + 10.0:.0f} s after it ended"

    def log(self, name):
        return "".join(self.outputs.get(name, [])[-60:])

    def close(self):
        for process in (self.driver, self.board):
            kill_test_process(process, signal.SIGTERM)  # the whole group
        self.latch.closed = True
        self.executor.shutdown()
        self.node.destroy_node()


@pytest.fixture
def h():
    # ROS: the session's own coordinated domain on this host (conftest).
    os.environ["GZ_PARTITION"] = f"mcg_board_test_{uuid.uuid4().hex[:8]}"
    os.environ["GZ_IP"] = "127.0.0.1"
    rclpy.init()
    with tempfile.TemporaryDirectory() as tmp:
        harness = Harness(Path(tmp))
        try:
            yield harness
        finally:
            harness.close()
            rclpy.shutdown()


def test_the_driver_arms_latches_writes_parameters_and_never_opens_by_itself(h):
    h.start_board()
    h.start_driver()
    # A fresh board reports OPEN: the driver adopts OPEN and writes its parameters.
    h.wait(h.link_status, lambda s: s.link_state == BoardLinkStatus.LINK_OK)
    h.wait(h.link_status, lambda s: s.parameter_state == BoardLinkStatus.PARAMETERS_IN_SYNC)
    h.wait(h.board_state, lambda s: "defaults=0" in s.data)
    # CLOSE arms the Gazebo latch; it latches on the conductor; the board reports CLOSED.
    assert h.command(False).gripper_command_response == GripperCommand.Response.GRIPPER_COMMAND_RESPONSE_SUCCESS
    h.wait(h.commanded, lambda s: s.command == GripperCommandState.COMMAND_CLOSE and s.board_status == 1, 8.0)
    assert h.latch.armed
    # On the ground, a gated OPEN is refused; nothing opens the latch.
    mark = time.monotonic()
    refused = h.command(True)
    assert refused.gripper_command_response == GripperCommand.Response.GRIPPER_COMMAND_RESPONSE_REFUSED
    # A driver restart while latched adopts CLOSE and never opens.
    kill_test_process(h.driver)
    h.wait_gone(DRIVER)
    time.sleep(0.5)
    h.commanded.clear()
    h.start_driver()
    h.wait(h.commanded, lambda s: s.command == GripperCommandState.COMMAND_CLOSE and s.board_status == 1, 8.0)
    time.sleep(1.5)
    assert "open" not in h.latch.since(mark) and h.latch.latched
    assert "adopted the board's state as the commanded state: close" in h.log("driver")
    # In flight with upward thrust, OPEN is accepted and releases the latch.
    h.px4 = "flying"
    time.sleep(0.5)
    accepted = h.command(True)
    assert accepted.gripper_command_response == GripperCommand.Response.GRIPPER_COMMAND_RESPONSE_SUCCESS, (
        accepted.message, h.latch.commands, h.log("board")[-4000:], h.log("driver")[-4000:])
    h.wait(h.commanded, lambda s: s.command == GripperCommandState.COMMAND_OPEN and s.board_status == 0, 8.0)
    # The board's OPEN report (serial, then ROS) and its Gazebo "open" (gz-transport)
    # take different paths: either may arrive first.
    assert h.latch_command("open", mark), (h.latch.commands, h.log("board")[-4000:], h.log("driver")[-3000:])


def test_a_board_restart_resends_the_parameters_and_a_live_change_reaches_the_board(h):
    h.start_board()
    h.start_driver()
    h.wait(h.link_status, lambda s: s.parameter_state == BoardLinkStatus.PARAMETERS_IN_SYNC)
    client = h.node.create_client(SetParameters, f"{DRIVER}/set_parameters")
    request = SetParameters.Request()
    request.parameters = [ParameterMsg(name="/payload/charger_gripper/board_charger_power_threshold",
                                       value=ParameterValue(type=ParameterType.PARAMETER_INTEGER, integer_value=120))]
    assert h.call(client, request).results[0].successful
    h.wait(h.board_state, lambda s: "charger_power_threshold=120" in s.data)
    # The board powers on again: counter 0, defaults in force; the driver re-sends.
    kill_test_process(h.board, signal.SIGTERM)
    h.start_board()
    h.wait(h.board_state, lambda s: "charger_power_threshold=120" in s.data and "defaults=0" in s.data, 20.0)


def test_a_false_latch_fault_reports_its_pattern(h):
    h.start_board(fault="flicker:1010")
    h.start_driver()
    h.wait(h.link_status, lambda s: s.link_state == BoardLinkStatus.LINK_OK)
    h.status.clear()
    assert h.command(False).gripper_command_response == GripperCommand.Response.GRIPPER_COMMAND_RESPONSE_SUCCESS
    deadline = time.monotonic() + 12.0
    while time.monotonic() < deadline and "FAULT" not in h.log("board"):
        time.sleep(0.2)
    assert "FAULT fault_false_latch=flicker:1010" in h.log("board")
    time.sleep(5.0)
    reported = [s.gripper_status for s in h.status]
    assert [1, 0, 1, 0] in [reported[i:i + 4] for i in range(len(reported))], reported
    assert h.latch_command("open")  # the fault dropped the latch
