"""The simulated board publishes its status at 1 Hz, like the real board,
while PX4's simulated charge input stays faster than PX4's 1 s
SIM_BAT_CHG_TOUT."""

import os
import subprocess
import time

import pytest

rclpy = pytest.importorskip("rclpy")
from ament_index_python.packages import get_package_prefix  # noqa: E402
from lifecycle_msgs.srv import ChangeState  # noqa: E402
from rclpy.qos import qos_profile_sensor_data  # noqa: E402
from lifecycle_msgs.msg import Transition  # noqa: E402
from magnetic_charger_gripper_interfaces.msg import GripperStatus  # noqa: E402
from px4_msgs.msg import SimBatteryCharge  # noqa: E402


@pytest.fixture
def node_process():
    # The session's own coordinated domain on this host (conftest).
    executable = os.path.join(
        get_package_prefix("magnetic_charger_gripper_sim"), "lib", "magnetic_charger_gripper_sim",
        "sim_charger_gripper_node")
    process = subprocess.Popen([executable], env=dict(os.environ),
                               stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    yield process
    process.terminate()
    process.wait(timeout=10)


def _transition(node, client, transition_id):
    request = ChangeState.Request()
    request.transition = Transition(id=transition_id)
    future = client.call_async(request)
    rclpy.spin_until_future_complete(node, future, timeout_sec=10.0)
    assert future.result() is not None and future.result().success


def test_board_status_at_one_hertz_and_px4_charge_input_faster(node_process):
    rclpy.init()
    node = rclpy.create_node("sim_charger_gripper_rate_test")
    try:
        client = node.create_client(ChangeState, "/payload/charger_gripper/charger_gripper/change_state")
        assert client.wait_for_service(timeout_sec=15.0)
        _transition(node, client, Transition.TRANSITION_CONFIGURE)
        _transition(node, client, Transition.TRANSITION_ACTIVATE)

        status_stamps, charge_stamps = [], []
        node.create_subscription(GripperStatus, "/payload/charger_gripper/gripper_status",
                                 lambda _: status_stamps.append(time.monotonic()), qos_profile_sensor_data)
        node.create_subscription(SimBatteryCharge, "/fmu/in/sim_battery_charge",
                                 lambda _: charge_stamps.append(time.monotonic()), qos_profile_sensor_data)
        time.sleep(0.5)
        start = time.monotonic()
        while time.monotonic() - start < 4.5:
            rclpy.spin_once(node, timeout_sec=0.01)

        status = [stamp for stamp in status_stamps if stamp >= start + 0.5]
        charge = [stamp for stamp in charge_stamps if stamp >= start + 0.5]
        # 4 s window: the board's 1 Hz status gives 3 to 5 samples.
        assert 3 <= len(status) <= 5, len(status)
        intervals = [b - a for a, b in zip(status, status[1:])]
        assert all(0.8 <= interval <= 1.2 for interval in intervals), intervals
        # PX4's charge input stays well inside SIM_BAT_CHG_TOUT (1 s).
        assert len(charge) >= 100, len(charge)
    finally:
        node.destroy_node()
        rclpy.shutdown()
