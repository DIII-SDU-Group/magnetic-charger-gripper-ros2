"""The simulated board never commands OPEN by itself.

Runs sim_charger_gripper_node against a fake Gazebo latch: gz-transport
publishers and subscribers only (no Gazebo server, no PX4), in a gz partition
and ROS domain of their own. The fake latch reports armed/latched like the
plugin and records every command the node sends ("open" / "armed").
"""

import os
import signal
import subprocess
import threading
import time
import uuid

import pytest

rclpy = pytest.importorskip("rclpy")
gz_transport = pytest.importorskip("gz.transport13")
from gz.msgs10.stringmsg_pb2 import StringMsg  # noqa: E402
from ament_index_python.packages import get_package_prefix  # noqa: E402
from lifecycle_msgs.msg import Transition  # noqa: E402
from lifecycle_msgs.srv import ChangeState, GetState  # noqa: E402
from rclpy.executors import MultiThreadedExecutor  # noqa: E402
from rclpy.qos import (  # noqa: E402
    QoSDurabilityPolicy,
    QoSHistoryPolicy,
    QoSProfile,
    QoSReliabilityPolicy,
    qos_profile_sensor_data,
)
from magnetic_charger_gripper_interfaces.msg import GripperCommandState  # noqa: E402
from magnetic_charger_gripper_interfaces.srv import GripperBenchOpen, GripperCommand  # noqa: E402
from px4_msgs.msg import VehicleLandDetected, VehicleLocalPositionSetpoint, VehicleStatus  # noqa: E402

NODE = "/payload/charger_gripper/charger_gripper"
LEASE_S = 20.0  # Fast DDS's default participant lease: how long a killed node's entries can stay


class FakeLatch:
    def __init__(self):
        self.node = gz_transport.Node()
        self.commands: list[tuple[float, str]] = []
        self.armed = True
        self.latched = True
        self.publisher = self.node.advertise("/sim/charger_gripper/state", StringMsg)
        self.node.subscribe(StringMsg, "/sim/charger_gripper/command", self._on_command)
        self.closed = False
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()

    def _on_command(self, msg):
        self.commands.append((time.monotonic(), msg.data))
        if msg.data == "open":
            self.armed = self.latched = False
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

    def close(self):
        self.closed = True
        self.thread.join(timeout=2.0)


@pytest.fixture
def env():
    # ROS: the session's own coordinated domain on this host (conftest).
    os.environ["GZ_PARTITION"] = f"mcg_gripper_test_{uuid.uuid4().hex[:8]}"
    os.environ["GZ_IP"] = "127.0.0.1"
    rclpy.init()
    latch = FakeLatch()
    node = rclpy.create_node("sim_charger_gripper_safety_test")
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    spinner = threading.Thread(target=executor.spin, daemon=True)
    spinner.start()
    harness = Harness(node, latch)
    yield harness
    harness.stop()
    latch.close()
    executor.shutdown()
    node.destroy_node()
    rclpy.shutdown()


class Harness:
    def __init__(self, node, latch):
        self.node = node
        self.latch = latch
        self.process = None
        self.px4 = "ground"
        latched = QoSProfile(reliability=QoSReliabilityPolicy.RELIABLE,
                             durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
                             history=QoSHistoryPolicy.KEEP_LAST, depth=1)
        self.commanded = []
        node.create_subscription(GripperCommandState, "/payload/charger_gripper/gripper_commanded",
                                 self.commanded.append, latched)
        self.status_pub = node.create_publisher(VehicleStatus, "/fmu/out/vehicle_status_v1", qos_profile_sensor_data)
        self.land_pub = node.create_publisher(VehicleLandDetected, "/fmu/out/vehicle_land_detected", qos_profile_sensor_data)
        self.setpoint_pub = node.create_publisher(
            VehicleLocalPositionSetpoint, "/fmu/out/vehicle_local_position_setpoint", qos_profile_sensor_data)
        node.create_timer(0.05, self._publish_px4)
        self.change_state = None
        self.gripper = None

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

    def start(self, ros_args=()):
        executable = os.path.join(
            get_package_prefix("magnetic_charger_gripper_sim"), "lib", "magnetic_charger_gripper_sim",
            "sim_charger_gripper_node")
        command = [executable, *(["--ros-args", *ros_args] if ros_args else [])]
        self.process = subprocess.Popen(command, env=dict(os.environ),
                                        stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        self.output = []
        self.commanded.clear()  # only this process's commanded state counts
        threading.Thread(target=lambda: self.output.extend(self.process.stdout), daemon=True).start()
        for client in (self.change_state, self.gripper, getattr(self, "bench", None)):
            if client is not None:
                self.node.destroy_client(client)
        self.change_state = self.node.create_client(ChangeState, f"{NODE}/change_state")
        self.gripper = self.node.create_client(GripperCommand, "/payload/charger_gripper/gripper_command")
        self.bench = self.node.create_client(GripperBenchOpen, "/payload/charger_gripper/bench_open")
        get_state = self.node.create_client(GetState, f"{NODE}/get_state")
        deadline = time.monotonic() + 20.0
        while time.monotonic() < deadline:
            if get_state.wait_for_service(timeout_sec=1.0):
                result = self.call(get_state, GetState.Request(), timeout=1.0, required=False)
                if result is not None and result.current_state.label == "unconfigured":
                    break
        else:
            raise AssertionError(f"the simulated node did not come up (process exit code {self.process.poll()}):\n"
                                 + "".join(self.output[-40:]))
        self.node.destroy_client(get_state)

    def call(self, client, request, timeout=10.0, required=True):
        future = client.call_async(request)
        deadline = time.monotonic() + timeout
        while not future.done() and time.monotonic() < deadline:
            time.sleep(0.02)
        if required:
            assert future.done(), "".join(self.output[-50:])
        return future.result() if future.done() else None

    def transition(self, transition_id, *, expect=True):
        request = ChangeState.Request()
        request.transition = Transition(id=transition_id)
        assert self.call(self.change_state, request).success is expect, "".join(self.output[-50:])

    def command(self, open_, *, operator_override=False):
        request = GripperCommand.Request()
        request.gripper_command = 0 if open_ else 1
        if operator_override:  # an operator's explicit Open and Close
            request.operator_override = True
        return self.call(self.gripper, request)

    def wait_commanded(self, predicate, timeout=6.0):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if self.commanded and predicate(self.commanded[-1]):
                return self.commanded[-1]
            time.sleep(0.05)
        raise AssertionError(f"last commanded state {self.commanded[-1:]}\n{''.join(self.output[-50:])}")

    def stop(self, sig=signal.SIGTERM):
        if self.process is not None and self.process.poll() is None:
            self.process.send_signal(sig)
            self.process.wait(timeout=10.0)
        time.sleep(0.5)
        # A killed process never says goodbye: its node and services stay in the
        # graph until its DDS participant's lease ends (19.8 s measured with
        # Fast DDS). A restart meanwhile meets the dead get_state server beside
        # the new one, and reaching the new node then took 1-5 s, and under
        # load past start()'s 20 s, so the next start waits until it is gone.
        deadline = time.monotonic() + LEASE_S + 10.0
        while time.monotonic() < deadline and self._node_in_graph():
            time.sleep(0.2)
        assert not self._node_in_graph(), f"{NODE} still in the graph {LEASE_S + 10.0:.0f} s after it ended"

    def _node_in_graph(self):
        return any(f"{namespace.rstrip('/')}/{name}" == NODE
                   for name, namespace in self.node.get_node_names_and_namespaces())


def test_restarts_on_the_cable_never_command_open_and_open_needs_flight(env):
    h = env
    h.start()
    h.transition(Transition.TRANSITION_CONFIGURE)
    h.transition(Transition.TRANSITION_ACTIVATE)
    h.wait_commanded(lambda s: s.command == GripperCommandState.COMMAND_CLOSE and s.board_status == 1)
    assert "open" not in h.latch.since()

    # Disarmed on the cable: OPEN refused with its reason.
    response = h.command(True)
    assert response.gripper_command_response == GripperCommand.Response.GRIPPER_COMMAND_RESPONSE_REFUSED
    assert "CLOSED" in response.message and "disarmed" in response.message

    # Lifecycle cycles: deactivate (used to release the latch), cleanup, configure.
    for transitions in ([Transition.TRANSITION_DEACTIVATE, Transition.TRANSITION_ACTIVATE],
                        [Transition.TRANSITION_DEACTIVATE, Transition.TRANSITION_CLEANUP,
                         Transition.TRANSITION_CONFIGURE, Transition.TRANSITION_ACTIVATE]):
        for transition_id in transitions:
            h.transition(transition_id)
            time.sleep(0.3)
        time.sleep(1.5)
        assert h.latch.latched and "open" not in h.latch.since()

    # Process restarts (crash and stop) while latched.
    for sig in (signal.SIGKILL, signal.SIGTERM):
        h.stop(sig)
        h.start()
        h.transition(Transition.TRANSITION_CONFIGURE)
        h.transition(Transition.TRANSITION_ACTIVATE)
        h.wait_commanded(lambda s: s.command == GripperCommandState.COMMAND_CLOSE and s.board_status == 1)
        assert h.latch.latched and "open" not in h.latch.since()

    # Leave Cable: armed, airborne with upward thrust: OPEN accepted.
    h.px4 = "flying"
    time.sleep(0.5)
    mark = time.monotonic()
    accepted = h.command(True)
    assert accepted.gripper_command_response == GripperCommand.Response.GRIPPER_COMMAND_RESPONSE_SUCCESS, accepted.message
    time.sleep(0.5)
    assert h.latch.since(mark) == ["open"]
    h.wait_commanded(lambda s: s.command == GripperCommandState.COMMAND_OPEN and s.board_status == 0)


def test_the_guis_operator_override_releases_on_the_cable_and_a_restart_adopts_close(env):
    h = env
    h.start()
    h.transition(Transition.TRANSITION_CONFIGURE)
    h.transition(Transition.TRANSITION_ACTIVATE)
    h.wait_commanded(lambda s: s.command == GripperCommandState.COMMAND_CLOSE and s.board_status == 1)

    # A restart while perched (Supervision's respawn): the latch holds, CLOSE adopted, no OPEN.
    h.stop(signal.SIGKILL)
    h.start()
    h.transition(Transition.TRANSITION_CONFIGURE)
    h.transition(Transition.TRANSITION_ACTIVATE)
    h.wait_commanded(lambda s: s.command == GripperCommandState.COMMAND_CLOSE and s.board_status == 1)
    assert h.latch.latched and "open" not in h.latch.since()
    assert "adopted the board's state as the commanded state: close" in "".join(h.output)

    # Without the override (automated callers): refused.
    refused = h.command(True)
    assert refused.gripper_command_response == GripperCommand.Response.GRIPPER_COMMAND_RESPONSE_REFUSED
    assert h.latch.latched and "open" not in h.latch.since()

    # The operator's Open, disarmed on the cable: accepted, with the override WARN.
    accepted = h.command(True, operator_override=True)
    assert accepted.gripper_command_response == GripperCommand.Response.GRIPPER_COMMAND_RESPONSE_SUCCESS, accepted.message
    assert "operator override" in accepted.message and "disarmed" in accepted.message
    time.sleep(0.5)
    assert "open" in h.latch.since() and not h.latch.latched
    h.wait_commanded(lambda s: s.command == GripperCommandState.COMMAND_OPEN and s.board_status == 0)
    time.sleep(1.5)
    assert h.commanded[-1].command == GripperCommandState.COMMAND_OPEN
    assert "withdrawn" not in h.commanded[-1].last_refusal_reason
    output = "".join(h.output)
    assert "OPERATOR OVERRIDE" in output, output[-3000:]


def test_without_an_interlock_the_bench_override_needs_only_px4(env):
    h = env
    h.px4 = "ground"  # a test conductor latched by hand, disarmed on the ground
    h.start()
    h.transition(Transition.TRANSITION_CONFIGURE)
    h.transition(Transition.TRANSITION_ACTIVATE)
    h.wait_commanded(lambda s: s.command == GripperCommandState.COMMAND_CLOSE and s.board_status == 1)
    request = GripperBenchOpen.Request()
    request.confirmation = "wrong"
    assert h.call(h.bench, request).response == GripperBenchOpen.Response.RESPONSE_REFUSED
    assert "open" not in h.latch.since()
    request.confirmation = GripperBenchOpen.Request.CONFIRMATION
    request.requested_by = "test@sim"
    response = h.call(h.bench, request)
    assert response.response == GripperBenchOpen.Response.RESPONSE_SUCCESS, response.message
    deadline = time.monotonic() + 3.0
    while "open" not in h.latch.since() and time.monotonic() < deadline:
        time.sleep(0.05)
    assert "open" in h.latch.since()


def test_an_interlock_that_cannot_be_loaded_fails_the_configure_transition(env):
    h = env
    h.start(["-p", "bench_interlock:=no_such_package/NoSuchInterlock"])
    h.transition(Transition.TRANSITION_CONFIGURE, expect=False)
    time.sleep(1.0)
    assert any("Cannot load the bench interlock" in line for line in h.output), "".join(h.output[-50:])
    assert h.latch.since() == []
