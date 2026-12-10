"""A bench interlock for the tests: the last std_msgs/String on
/test/bench_interlock (latched) is the refusal reason; "" allows; nothing
received refuses."""

from rclpy.qos import QoSDurabilityPolicy, QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy
from std_msgs.msg import String

from magnetic_charger_gripper.bench_interlock import BenchInterlock

TOPIC = "/test/bench_interlock"
LATCHED = QoSProfile(reliability=QoSReliabilityPolicy.RELIABLE, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
                     history=QoSHistoryPolicy.KEEP_LAST, depth=1)


class TopicBenchInterlock(BenchInterlock):
    def __init__(self, node):
        super().__init__(node)
        self.reason = None
        self.subscriptions = [node.create_subscription(String, TOPIC, self._on_reason, LATCHED)]

    def _on_reason(self, msg):
        self.reason = msg.data

    def problem(self, now):
        if self.reason is None:
            return "the test interlock has reported nothing"
        return self.reason or None
