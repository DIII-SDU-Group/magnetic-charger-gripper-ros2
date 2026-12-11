"""Charger/gripper node: the single choke point for every gripper command.

A perched aircraft hangs disarmed under the line, held only by the magnetic
gripper, so this node never commands OPEN by itself and refuses OPEN unless
the board already reports OPEN or PX4 reports the aircraft in flight with
upward thrust (magnetic_charger_gripper.gripper_safety; README.md). An
operator's explicit Open and Close carry the operator's override
(``GripperCommand.operator_override``): the gate is skipped with a WARN naming
what it overrode, and an overridden OPEN stays commanded until a CLOSE.

- nothing is written to the board before its first valid status frame after
  the port (re)opens; the first frame since start sets the commanded state
  (CLOSED -> close, OPEN -> open); activation, deactivation, cleanup,
  shutdown and errors write nothing;
- serial errors in any callback are logged, the port is closed and reopened
  every second, and writing resumes only after a fresh frame;
- the commanded state, the board status and the last refused OPEN are
  published, latched, on ``gripper_commanded`` (GripperCommandState);
- the bench override (``bench_open``) also asks the integrator's bench
  interlock, the class the ``bench_interlock`` parameter names
  (magnetic_charger_gripper.bench_interlock);
- protocol 2.1 (PROTOCOL.md): status frames and acks are framed, checked and
  counted (magnetic_charger_gripper.protocol); a board of another protocol
  version (a firmware 2.0 board too) is reported and never driven;
- the board's runtime parameters are written at start, after a board
  restart or "defaults in effect", and on every change, each frame checked by
  its ack (magnetic_charger_gripper.board_parameters); writes wait while the
  link is not up;
- every serial write (a two-byte open or close command or a whole 7-byte
  frame) goes through one writer, as one write() call: a command or frame is
  never split or interleaved.

Parameters are plain ROS parameters with absolute names under
``/payload/charger_gripper/`` (README.md lists them); they are read when the
node configures.
"""

from typing import Optional

import rclpy
from rclpy.lifecycle import Node, State, TransitionCallbackReturn
from rclpy.wait_for_message import wait_for_message

from rclpy.qos import (
    QoSDurabilityPolicy,
    QoSHistoryPolicy,
    QoSProfile,
    QoSReliabilityPolicy,
    qos_profile_sensor_data,
)
from rclpy.clock import Clock, ClockType
from rclpy.time import Time

from std_msgs.msg import Float32
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from rcl_interfaces.msg import IntegerRange, ParameterDescriptor, SetParametersResult

from magnetic_charger_gripper_interfaces.msg import (
    BoardLinkStatus,
    BoardStatus,
    ChargerOperatingMode,
    ChargerStatus,
    GripperCommandState,
    GripperStatus,
)
from magnetic_charger_gripper_interfaces.srv import GripperBenchOpen, GripperCommand
from px4_msgs.msg import VehicleLandDetected, VehicleLocalPositionSetpoint, VehicleStatus

from magnetic_charger_gripper.bench_interlock import load_bench_interlock
from magnetic_charger_gripper.gripper_safety import (
    RESPONSE_ERROR,
    RESPONSE_REFUSED,
    GripperController,
    Px4State,
)
from magnetic_charger_gripper.board_parameters import (
    STATE_DEFERRED,
    STATE_DEGRADED,
    STATE_IN_SYNC,
    STATE_SYNCING,
    BoardParameterSync,
)
from magnetic_charger_gripper.protocol import (
    CHARGER_POWER_THRES,
    CLOSE_COMMAND,
    OPEN_COMMAND,
    PROTOCOL_VERSION,
    PROTOCOL_VERSION_2_0,
    THRESHOLD_HIGH,
    THRESHOLD_LOW,
    Ack,
    MovingAverage,
    StatusFrame,
    StreamParser,
    parameter_problem,
    protocol_version_name,
)

from threading import Lock, Thread
from time import monotonic, sleep
import traceback

import serial
import os
import sys
import gc

# A debugpy listener for development (SIMULATION=true and a
# CHARGER_GRIPPER_DEBUG_PORT); the driver itself always talks to a board.
SIMULATION = os.environ.get('SIMULATION', 'false').lower() == 'true'

# Reopen a lost or closed serial port this often (nothing is written until
# the board reports again).
SERIAL_RECONNECT_PERIOD_S = 1.0
# An open port without a status frame for this long is closed and reopened
# (a wedged adapter); nothing is written until the board reports again.
SERIAL_SILENCE_REOPEN_S = 5.0
# An OPEN (and a bench OPEN) is judged on fresh PX4 samples only: a request
# waits at most this long in total for a fresh sample of every gate input
# whose last one is older than its fresh age (vehicle time), instead of
# judging, and refusing on, a sample left over from an earlier decision. The
# setpoint subscription stays this long after it is needed.
PX4_FRESH_WAIT_S = 2.0
SETPOINT_FRESH_AGE_S = 0.2
STATUS_FRESH_AGE_S = 1.0
SETPOINT_LINGER_S = 5.0
# GripperCommandState is republished at least this often.
COMMANDED_STATE_PERIOD_S = 1.0
# Log the same callback error at most this often.
ERROR_LOG_PERIOD_S = 5.0

# The parameters' namespace (absolute names, so an integrator's parameter
# server can manage them by name).
PARAMETER_PREFIX = "/payload/charger_gripper/"
GRIPPER_COMMAND_INTERFACES = ("serial", "gpio")
# The board's runtime parameters (protocol 2.1): ROS parameter -> board id.
BOARD_PARAMETERS = {
    "/payload/charger_gripper/board_threshold_high_mode3_mode1": THRESHOLD_HIGH,
    "/payload/charger_gripper/board_threshold_low_mode3_mode1": THRESHOLD_LOW,
    "/payload/charger_gripper/board_charger_power_threshold": CHARGER_POWER_THRES,
}
# Board parameter writes need a board status frame at most this old.
PARAMETER_WRITE_FRAME_MAX_AGE_S = 2.5
LINK_STATUS_PERIOD_S = 1.0


def keep_dtr_on_close(port: serial.Serial) -> None:
    """Clear HUPCL so closing the port (a node stop or crash) does not drop DTR.

    Boards with a DTR-triggered auto-reset would otherwise reset on the next
    open, and a reset must never release a latched gripper. Opening keeps
    DTR asserted as before.
    """
    import termios
    fd = port.fileno()
    attributes = termios.tcgetattr(fd)
    attributes[2] &= ~termios.HUPCL
    termios.tcsetattr(fd, termios.TCSANOW, attributes)


class ChargerGripperNode(Node):
    def __init__(
            self,
            node_name="charger_gripper",
            node_namespace="/payload/charger_gripper"
        ):
        super().__init__(node_name, namespace=node_namespace)

        self.get_logger().info("Initializing Charger Gripper Node...")


        # Logging of the status stream: an unknown status value is warned
        # once per value; the link's counters are on link_status.
        self._warned_values: set[tuple[str, int]] = set()

        # The link's timers (reading the board, reconnecting, resending the
        # command, the periodic state) run on a steady clock, like the rest of
        # the link logic (monotonic()): with use_sim_time the node's ROS clock
        # stands still until /clock is published, while the board keeps
        # sending, and the silence check would then reopen the port.
        self.link_clock_ = Clock(clock_type=ClockType.STEADY_TIME)

        log_level = os.environ.get('CHARGER_GRIPPER_LOG_LEVEL')

        if log_level is not None:
            log_level = log_level.upper()

            if log_level == 'DEBUG':
                self.get_logger().set_level(rclpy.logging.LoggingSeverity.DEBUG)
            elif log_level == 'INFO':
                self.get_logger().set_level(rclpy.logging.LoggingSeverity.INFO)
            elif log_level == 'WARN':
                self.get_logger().set_level(rclpy.logging.LoggingSeverity.WARN)
            elif log_level == 'ERROR':
                self.get_logger().set_level(rclpy.logging.LoggingSeverity.ERROR)
            elif log_level == 'FATAL':
                self.get_logger().set_level(rclpy.logging.LoggingSeverity.FATAL)

        pub_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1
        )
        latched_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.RELIABLE,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1
        )

        self.gripper_status_pub_ = self.create_publisher(GripperStatus, "gripper_status", pub_qos)
        self.battery_voltage_pub_ = self.create_publisher(Float32, "battery_voltage", pub_qos)
        self.charging_power_pub_ = self.create_publisher(Float32, "charging_power", pub_qos)
        self.charger_operating_mode_pub_ = self.create_publisher(ChargerOperatingMode, "charger_operating_mode", pub_qos)
        self.charger_status_pub_ = self.create_publisher(ChargerStatus, "charger_status", pub_qos)
        self.gripper_commanded_pub_ = self.create_publisher(GripperCommandState, "gripper_commanded", latched_qos)
        # Protocol v2: every valid status frame, and the link's and the board
        # parameters' state (latched, on change and every 1 s), also on
        # /diagnostics.
        self.board_status_pub_ = self.create_publisher(BoardStatus, "board_status", pub_qos)
        self.link_status_pub_ = self.create_publisher(BoardLinkStatus, "link_status", latched_qos)
        self.diagnostics_pub_ = self.create_publisher(DiagnosticArray, "/diagnostics", 10)

        # The OPEN gate's inputs. PX4's uXRCE-DDS topics are best effort.
        # PX4's samples judge the (simulated) vehicle: vehicle time.
        self.px4_ = Px4State(clock=self._vehicle_now)
        self.create_subscription(
            VehicleStatus, "/fmu/out/vehicle_status_v1",
            lambda msg: self.px4_.on_vehicle_status(msg.arming_state, monotonic()),
            qos_profile_sensor_data)
        self.create_subscription(
            VehicleLandDetected, "/fmu/out/vehicle_land_detected",
            lambda msg: self.px4_.on_land_detected(
                msg.landed, msg.maybe_landed, msg.ground_contact, msg.freefall, monotonic()),
            qos_profile_sensor_data)
        # PX4's thrust setpoint arrives every control cycle (50-100 Hz): it is
        # subscribed only while an OPEN is being decided or awaits the
        # board's confirmation (each Python callback costs CPU on the Pi).
        self.setpoint_sub_ = None
        self.setpoint_needed_until_ = 0.0
        # The integrator's bench interlock ("module:Class"; "" for none),
        # created at configure (bench_interlock.py).
        self.declare_parameter("bench_interlock", "")
        self.bench_interlock_ = None
        self._declare_parameters()

        self.controller_ = None
        self.parser_ = StreamParser()
        self.parameter_sync_ = None
        self.write_lock_ = Lock()
        self.link_state_logged_ = None
        self.last_board_frame_: StatusFrame | None = None
        self.add_on_set_parameters_callback(self._validate_board_parameters)
        self.add_post_set_parameters_callback(self._board_parameters_changed)
        self.ser_ = None
        self.serial_opened_at_ = 0.0
        self.pi_gpio_ = None
        self.gpio_output_set_ = False
        self.active_ = False
        self.serial_gripper_cmd_timer_ = None
        self.serial_reconnect_timer_ = None
        self.status_timer_ = None
        self.commanded_state_timer_ = None
        self.gripper_command_srv_ = None
        self.bench_open_srv_ = None
        self.error_log_times_ = {}

        self.get_logger().info("Charger Gripper Node initialized.")

    def _declare_parameters(self) -> None:
        """The driver's parameters with their defaults (the board's protocol,
        PROTOCOL.md); all are read when the node configures."""
        self.declare_parameter("/payload/charger_gripper/status_feedback", True)
        self.declare_parameter("/payload/charger_gripper/command_interface", "serial")
        self.declare_parameter("/payload/charger_gripper/gripper_open_command", 0)
        self.declare_parameter("/payload/charger_gripper/gripper_close_command", 1)
        self.declare_parameter("/payload/charger_gripper/serial_port", "/dev/ttyACM0")
        self.declare_parameter("/payload/charger_gripper/serial_baudrate", 115200)
        self.declare_parameter("/payload/charger_gripper/serial_timeout", 0.1)
        self.declare_parameter("/payload/charger_gripper/gripper_command_serial_period_ms", 500)
        self.declare_parameter("/payload/charger_gripper/gpio_pin", 17)
        self.declare_parameter("/payload/charger_gripper/status_timer_period_ms", 100)
        self.declare_parameter("/payload/charger_gripper/battery_voltage_average_frames", 5)
        self.declare_parameter("/payload/charger_gripper/charging_power_average_frames", 3)
        # The board's runtime parameters (PROTOCOL.md), editable at run time:
        # written to the board at once, LOW <= HIGH enforced here.
        self.declare_parameter(
            "/payload/charger_gripper/board_threshold_high_mode3_mode1", 2120,
            ParameterDescriptor(description="Board THRESHOLD_HIGH_MODE3_MODE1 (raw ADC, high P&O phase)",
                                integer_range=[IntegerRange(from_value=1948, to_value=4095, step=1)]))
        self.declare_parameter(
            "/payload/charger_gripper/board_threshold_low_mode3_mode1", 2000,
            ParameterDescriptor(description="Board THRESHOLD_LOW_MODE3_MODE1 (raw ADC, low P&O phase); <= HIGH",
                                integer_range=[IntegerRange(from_value=0, to_value=2148, step=1)]))
        self.declare_parameter(
            "/payload/charger_gripper/board_charger_power_threshold", 50,
            ParameterDescriptor(description="Board CHARGER_POWER_THRES (W x 10): charging and closed at or above",
                                integer_range=[IntegerRange(from_value=10, to_value=1000, step=1)]))

    def _parameter_problem(self) -> str | None:
        """Why the configured parameters cannot work, or None."""
        interface = self.get_parameter("/payload/charger_gripper/command_interface").value
        if interface not in GRIPPER_COMMAND_INTERFACES:
            return f"invalid gripper command interface {interface!r} (serial or gpio)"
        minimums = (
            ("serial_timeout", 0.01,
             self.get_parameter("/payload/charger_gripper/serial_timeout").value),
            ("gripper_command_serial_period_ms", 1,
             self.get_parameter("/payload/charger_gripper/gripper_command_serial_period_ms").value),
            ("gpio_pin", 0,
             self.get_parameter("/payload/charger_gripper/gpio_pin").value),
            ("status_timer_period_ms", 1,
             self.get_parameter("/payload/charger_gripper/status_timer_period_ms").value),
            ("battery_voltage_average_frames", 1,
             self.get_parameter("/payload/charger_gripper/battery_voltage_average_frames").value),
            ("charging_power_average_frames", 1,
             self.get_parameter("/payload/charger_gripper/charging_power_average_frames").value),
        )
        for name, minimum, value in minimums:
            if value < minimum:
                return f"{PARAMETER_PREFIX}{name} is {value}, below its minimum {minimum}"
        return None

    def _destroy_bench_interlock(self) -> None:
        interlock, self.bench_interlock_ = self.bench_interlock_, None
        if interlock is not None:
            try:
                interlock.destroy()
            except Exception as exc:
                self.get_logger().warn(f"ChargerGripperNode: the bench interlock's destroy() failed: {exc}")

    def _log_callback_error(self, where: str, exc: BaseException) -> None:
        now = monotonic()
        last = self.error_log_times_.get(where)
        if last is None or now - last >= ERROR_LOG_PERIOD_S:
            self.error_log_times_[where] = now
            self.get_logger().error(f"ChargerGripperNode.{where}(): {type(exc).__name__}: {exc}")
            self.get_logger().debug(traceback.format_exc())

    def on_configure(
        self,
        state: State
    ) -> TransitionCallbackReturn:
        self.get_logger().info("ChargerGripperNode.on_configure()")
        try:
            ret = super().on_configure(state)

            if ret != TransitionCallbackReturn.SUCCESS:
                self.get_logger().error(f"ChargerGripperNode.on_configure(): the lifecycle base transition returned {ret}")
                return ret

            problem = self._parameter_problem()
            if problem is not None:
                self.get_logger().fatal(f"ChargerGripperNode.on_configure(): {problem}")
                return TransitionCallbackReturn.FAILURE

            self.get_logger().info("Configuration loaded.")

            self.gripper_command_only_ = not self.get_parameter("/payload/charger_gripper/status_feedback").value
            self.gripper_command_interface_ = self.get_parameter("/payload/charger_gripper/command_interface").value
            self.gripper_open_command_ = self.get_parameter("/payload/charger_gripper/gripper_open_command").value
            self.gripper_close_command_ = self.get_parameter("/payload/charger_gripper/gripper_close_command").value

            self.charger_gripper_serial_port_ = self.get_parameter("/payload/charger_gripper/serial_port").value
            self.charger_gripper_serial_baudrate_ = self.get_parameter("/payload/charger_gripper/serial_baudrate").value
            self.charger_gripper_serial_timeout_ = self.get_parameter("/payload/charger_gripper/serial_timeout").value
            self.gripper_command_serial_period_ms_ = self.get_parameter("/payload/charger_gripper/gripper_command_serial_period_ms").value
            self.charger_gripper_rpi_gpio_pin_ = self.get_parameter("/payload/charger_gripper/gpio_pin").value
            self.status_timer_period_ms_ = self.get_parameter("/payload/charger_gripper/status_timer_period_ms").value

            # The board's status stream is the gripper's feedback.
            self.feedback_ = not self.gripper_command_only_
            # The serial port carries the status stream, the commands, or both.
            self.uses_serial_ = self.gripper_command_interface_ == "serial" or self.feedback_

            if self.feedback_:
                # The board sends instantaneous values; the averages are the driver's.
                self.battery_voltage_average_ = MovingAverage(self.get_parameter("/payload/charger_gripper/battery_voltage_average_frames").value)
                self.charging_power_average_ = MovingAverage(self.get_parameter("/payload/charger_gripper/charging_power_average_frames").value)

            # A missing or broken interlock fails the configure transition.
            interlock = self.get_parameter("bench_interlock").value
            try:
                self.bench_interlock_ = load_bench_interlock(interlock, self)
            except Exception as exc:
                self.get_logger().fatal(
                    f"ChargerGripperNode.on_configure(): cannot load the bench interlock {interlock!r}: "
                    f"{type(exc).__name__}: {exc}")
                return TransitionCallbackReturn.FAILURE
            if self.bench_interlock_ is not None:
                self.get_logger().info(f"Bench interlock: {interlock}.")

            self.parser_ = StreamParser()
            self.last_board_frame_ = None
            self.gripper_status_msg_ = GripperStatus()

            # A fresh commanded state: UNKNOWN until the board's first frame
            # (or, without feedback, the first command) sets it.
            self.controller_ = GripperController(
                self._write_gripper_command,
                feedback=self.feedback_,
                px4=self.px4_,
                info=self.get_logger().info,
                warn=self.get_logger().warn,
                error=self.get_logger().error,
                expected_latch=self._expected_latch,
            )
            # The board's runtime parameters exist only with the v2 serial
            # status stream; they are written once the link is up.
            self.parameter_sync_ = None
            if self.feedback_:
                self.parameter_sync_ = BoardParameterSync(
                    self._write_frame,
                    desired=self._desired_board_parameters,
                    may_send=self._parameter_write_problem,
                    info=self.get_logger().info,
                    warn=self.get_logger().warn,
                    error=self.get_logger().error,
                )
                problem = self.parameter_sync_.desired_changed()
                if problem:
                    self.get_logger().fatal(f"ChargerGripperNode.on_configure(): board parameters: {problem}")
                    return TransitionCallbackReturn.FAILURE

            return TransitionCallbackReturn.SUCCESS
        except Exception:
            self.get_logger().error("ChargerGripperNode.on_configure(): Exception raised.")
            self.get_logger().error(traceback.format_exc())
            self._destroy_bench_interlock()
            return TransitionCallbackReturn.ERROR

    def on_cleanup(
        self,
        state: State
    ) -> TransitionCallbackReturn:
        self.get_logger().info("ChargerGripperNode.on_cleanup()")

        ret = super().on_cleanup(state)

        if ret != TransitionCallbackReturn.SUCCESS:
            self.get_logger().error(f"ChargerGripperNode.on_cleanup(): the lifecycle base transition returned {ret}")
            return ret

        # Nothing is written: the board keeps its state.
        self._stop_io()
        self.controller_ = None
        self.parameter_sync_ = None
        self._destroy_bench_interlock()
        gc.collect()

        return TransitionCallbackReturn.SUCCESS

    def on_activate(
        self,
        state: State
    ) -> TransitionCallbackReturn:
        self.get_logger().info("ChargerGripperNode.on_activate()")

        try:
            ret = super().on_activate(state)

            if ret != TransitionCallbackReturn.SUCCESS:
                self.get_logger().error(f"ChargerGripperNode.on_activate(): the lifecycle base transition returned {ret}")
                return ret

            if self.uses_serial_:
                self.get_logger().info("ChargerGripperNode.on_activate(): Opening serial port; nothing is written until the board reports.")
                # A missing port fails the activation (entity degraded) as before.
                self._open_serial()
                self.serial_reconnect_timer_ = self.create_timer(
                    SERIAL_RECONNECT_PERIOD_S, self._serial_reconnect_callback, clock=self.link_clock_)

            if self.gripper_command_interface_ == "gpio":
                # Only GPIO-wired aircraft need the pigpio daemon client. The
                # pin is not touched until the first command.
                import pigpio
                self.pigpio_ = pigpio
                self.pi_gpio_ = pigpio.pi()
                if not self.pi_gpio_.connected:
                    raise RuntimeError("pigpio daemon not reachable")
                self.gpio_output_set_ = False
                if not self.uses_serial_:
                    self.controller_.link_opened(monotonic())

            # Resends the commanded state (serial) / level (GPIO), only
            # after a fresh frame, and withdraws an unconfirmed OPEN.
            self.get_logger().info("ChargerGripperNode.on_activate(): Starting gripper command timer.")
            self.serial_gripper_cmd_timer_ = self.create_timer(
                timer_period_sec=self.gripper_command_serial_period_ms_ / 1000.0,
                callback=self.send_serial_gripper_cmd_callback,
                clock=self.link_clock_,
            )

            self.status_timer_ = self.create_timer(
                self.status_timer_period_ms_ / 1000,
                self.status_timer_callback,
                clock=self.link_clock_,
            )
            self.commanded_state_timer_ = self.create_timer(
                COMMANDED_STATE_PERIOD_S, self._periodic_state_callback, clock=self.link_clock_)

            self.gripper_command_srv_ = self.create_service(
                GripperCommand,
                "gripper_command",
                self.gripper_command_srv_callback
            )
            self.bench_open_srv_ = self.create_service(
                GripperBenchOpen,
                "bench_open",
                self.bench_open_srv_callback
            )
            self.active_ = True
            self.publish_commanded_state()

        except Exception as e:
            self.get_logger().error(
                f"ChargerGripperNode.on_activate(): {type(e).__name__}: {e}; the payload capability is unavailable")
            self._stop_io()
            raise e

        self.get_logger().info("ChargerGripperNode.on_activate(): Charger gripper node activated.")
        return TransitionCallbackReturn.SUCCESS

    def on_deactivate(
        self,
        state: State
    ) -> TransitionCallbackReturn:
        self.get_logger().info("ChargerGripperNode.on_deactivate()")

        ret = super().on_deactivate(state)

        if ret != TransitionCallbackReturn.SUCCESS:
            self.get_logger().error(f"ChargerGripperNode.on_deactivate(): the lifecycle base transition returned {ret}")
            return ret

        # Stop writing; command no state change.
        self._stop_io()

        return TransitionCallbackReturn.SUCCESS

    def on_shutdown(
        self,
        state: State
    ) -> TransitionCallbackReturn:
        self.get_logger().info("ChargerGripperNode.on_shutdown()")

        ret = super().on_shutdown(state)

        if ret != TransitionCallbackReturn.SUCCESS:
            self.get_logger().error(f"ChargerGripperNode.on_shutdown(): the lifecycle base transition returned {ret}")
            return ret

        self._stop_io()
        self._destroy_bench_interlock()

        def shutdown():
            sleep(1)
            if rclpy.ok():
                try:
                    rclpy.shutdown()
                except Exception as exc:
                    self.get_logger().debug(f"rclpy shutdown already completed: {exc}")

        shutdown_thread = Thread(target=shutdown)
        shutdown_thread.start()

        return TransitionCallbackReturn.SUCCESS

    def _warn_unknown_value(self, kind: str, value: int) -> None:
        """An unknown status value: WARN once per value, DEBUG after that."""
        key = (kind, int(value))
        if key in self._warned_values:
            self.get_logger().debug(f"Received unknown {kind} {value}. Publishing anyways.")
            return
        self._warned_values.add(key)
        self.get_logger().warn(  # log: edge _warned_values
            f"Received unknown {kind} {value}. Publishing anyways (warned once per value).")

    def on_error(
        self,
        state: State
    ) -> TransitionCallbackReturn:
        ret = super().on_error(state)
        self.get_logger().error(
            f"ChargerGripperNode.on_error(): lifecycle error in state {state.label}; stopping the serial I/O")
        # Stop writing; command no state change.
        self._stop_io()
        exc_type, exc_value, _ = sys.exc_info()
        if exc_type is not None:
            self.get_logger().error(traceback.format_exc())
        elif exc_value is not None:
            self.get_logger().error(str(exc_value))
        return ret

    # ------------------------------------------------------------------ I/O
    def _stop_io(self) -> None:
        """Cancel every timer and service and close the interfaces; write nothing."""
        self.active_ = False
        for name in ("serial_gripper_cmd_timer_", "serial_reconnect_timer_", "status_timer_",
                     "commanded_state_timer_"):
            timer = getattr(self, name, None)
            if timer is not None:
                try:
                    timer.cancel()
                    self.destroy_timer(timer)
                except Exception as exc:
                    self.get_logger().warn(f"ChargerGripperNode: could not destroy {name}: {exc}")
                setattr(self, name, None)
        for name in ("gripper_command_srv_", "bench_open_srv_"):
            service = getattr(self, name, None)
            if service is not None:
                try:
                    self.destroy_service(service)
                except Exception as exc:
                    self.get_logger().warn(f"ChargerGripperNode: could not destroy {name}: {exc}")
                setattr(self, name, None)
        self._close_serial()
        if self.parameter_sync_ is not None:
            self.parameter_sync_.link_lost()
        if self.pi_gpio_ is not None:
            try:
                # pigpio leaves the pin's level as it is.
                self.pi_gpio_.stop()
            except Exception as exc:
                self.get_logger().warn(f"ChargerGripperNode: pigpio stop failed: {exc}")
            self.pi_gpio_ = None
        if self.setpoint_sub_ is not None:
            try:
                self.destroy_subscription(self.setpoint_sub_)
            except Exception as exc:
                self.get_logger().warn(f"ChargerGripperNode: could not destroy the setpoint subscription: {exc}")
            self.setpoint_sub_ = None
            self.setpoint_needed_until_ = 0.0
        if self.controller_ is not None:
            self.controller_.link_closed(monotonic())

    def _expected_latch(self, now: float) -> Optional[str]:
        """The integrator's reason a latch while armed is expected (a cable
        landing), from its bench interlock; None without one."""
        interlock = self.bench_interlock_
        check = getattr(interlock, "expected_latch", None) if interlock is not None else None
        return check(now) if callable(check) else None

    def _vehicle_now(self) -> Optional[float]:
        """The vehicle's time in seconds for PX4 sample ages (gripper_safety.Px4State):
        the ROS clock under use_sim_time (simulation time; None until /clock
        arrives), else the monotonic clock as before. The board link's own
        timing stays monotonic (real I/O)."""
        clock = self.get_clock()
        if clock.ros_time_is_active:
            nanoseconds = clock.now().nanoseconds
            return nanoseconds / 1e9 if nanoseconds > 0 else None
        return monotonic()

    def _open_serial(self) -> None:
        port = serial.Serial(
            port=self.charger_gripper_serial_port_,
            baudrate=self.charger_gripper_serial_baudrate_,
            timeout=self.charger_gripper_serial_timeout_,
        )
        try:
            keep_dtr_on_close(port)
        except Exception as exc:
            self.get_logger().warn(f"ChargerGripperNode: could not clear HUPCL on the serial port: {exc}")
        self.ser_ = port
        self.serial_opened_at_ = monotonic()
        self.parser_.reset()
        self.controller_.link_opened(monotonic())
        self.get_logger().info("ChargerGripperNode: serial port open; waiting for the board's status frame before writing.")

    def _close_serial(self) -> None:
        port, self.ser_ = self.ser_, None
        if port is not None:
            try:
                port.close()
            except Exception as exc:
                self.get_logger().warn(f"ChargerGripperNode: serial close failed: {exc}")

    def _serial_lost(self, where: str, exc: BaseException) -> None:
        self._log_callback_error(where, exc)
        self._close_serial()
        if self.controller_ is not None:
            self.controller_.link_lost(f"{type(exc).__name__}: {exc}", monotonic())
        if self.parameter_sync_ is not None:
            self.parameter_sync_.link_lost()
        self.publish_commanded_state()

    def _serial_reconnect_callback(self) -> None:
        try:
            if not self.active_:
                return
            if self.ser_ is not None:
                if not self.feedback_:
                    return
                now = monotonic()
                last = max(self.serial_opened_at_, self.controller_.last_frame_time or 0.0)
                if now - last <= SERIAL_SILENCE_REOPEN_S:
                    return
                self._close_serial()
                self.controller_.link_lost(
                    f"no valid status frame for {now - last:.1f} s; reopening the serial port", now)
                if self.parameter_sync_ is not None:
                    self.parameter_sync_.link_lost()
            self._open_serial()
            self.get_logger().info("ChargerGripperNode: serial port reopened.")  # log: edge (the port was reopened)
            self.publish_commanded_state()
        except Exception as exc:
            self._log_callback_error("_serial_reconnect_callback", exc)

    def _write_gripper_command(self, command: str) -> None:
        """The controller's writer; raises on an I/O error. Serial: the
        protocol's two-byte command, as one write(); GPIO: the level that
        gripper_open_command / gripper_close_command give."""
        if self.gripper_command_interface_ == "gpio":
            value = self.gripper_open_command_ if command == "open" else self.gripper_close_command_
            if self.pi_gpio_ is None:
                raise RuntimeError("pigpio is not connected")
            level = 0 if value == 0x00 else 1
            # Set the level before switching the pin to output: no glitch.
            self.pi_gpio_.write(self.charger_gripper_rpi_gpio_pin_, level)
            if not self.gpio_output_set_:
                self.pi_gpio_.set_mode(self.charger_gripper_rpi_gpio_pin_, self.pigpio_.OUTPUT)
                self.gpio_output_set_ = True
            return
        self._serial_write(OPEN_COMMAND if command == "open" else CLOSE_COMMAND)

    def _serial_write(self, data: bytes) -> None:
        """The single serial writer: a two-byte command or a whole frame, as
        one write() call, never interleaved with another write. Raises on an I/O
        error (the caller closes the link: a partial frame is never
        continued, and the board drops it after 100 ms)."""
        with self.write_lock_:
            if self.ser_ is None:
                raise RuntimeError("serial port is not open")
            written = self.ser_.write(data)
            if written is not None and written != len(data):
                raise RuntimeError(f"short write: {written} of {len(data)} bytes")

    def _write_frame(self, frame: bytes) -> bool:
        """The parameter sync's writer: True when the whole frame was written."""
        try:
            self._serial_write(frame)
            return True
        except Exception as exc:
            self._serial_lost("_write_frame", exc)
            return False

    # ------------------------------------------------- board parameters
    def _desired_board_parameters(self) -> dict:
        """Read at each use: on configure and on every change."""
        return {
            THRESHOLD_HIGH.id: int(self.get_parameter("/payload/charger_gripper/board_threshold_high_mode3_mode1").value),
            THRESHOLD_LOW.id: int(self.get_parameter("/payload/charger_gripper/board_threshold_low_mode3_mode1").value),
            CHARGER_POWER_THRES.id: int(self.get_parameter("/payload/charger_gripper/board_charger_power_threshold").value),
        }

    def _validate_board_parameters(self, parameters) -> SetParametersResult:
        """Refuse an out-of-range board parameter or LOW > HIGH (the board
        would refuse it too)."""
        changed = {p.name: p.value for p in parameters if p.name in BOARD_PARAMETERS}
        if not changed:
            return SetParametersResult(successful=True)
        values = {}
        for name, spec in BOARD_PARAMETERS.items():
            value = changed.get(name, self.get_parameter(name).value if self.has_parameter(name) else spec.default)
            if not isinstance(value, int) or isinstance(value, bool):
                return SetParametersResult(successful=False, reason=f"{name} must be an integer")
            values[spec.id] = value
        problem = parameter_problem(values)
        return SetParametersResult(successful=problem is None, reason=problem or "")

    def _board_parameters_changed(self, parameters) -> None:
        """A live change (the configuration server, ros2 param set): write it
        to the board at once (on the next tick)."""
        if self.parameter_sync_ is None or not any(p.name in BOARD_PARAMETERS for p in parameters):
            return
        problem = self.parameter_sync_.desired_changed()
        if problem:
            self.get_logger().error(f"Charger/gripper: board parameters not applied: {problem}")

    def _parameter_write_problem(self, now: float) -> str | None:
        """Why no parameter frame may be written now, or None. Frames go out
        in any gripper state: in protocol 2.1 no frame, nor any part of a frame
        that lost bytes, is an open or close command (PROTOCOL.md)."""
        if self.ser_ is None or self.controller_ is None or not self.controller_.ready():
            return "the board link is not up"
        if self.parser_.version_mismatch:
            return "the board speaks another protocol version"
        frame, last = self.last_board_frame_, self.parser_.last_status_time
        if frame is None or last is None or now - last > PARAMETER_WRITE_FRAME_MAX_AGE_S:
            return "no fresh board status frame"
        return None

    # ------------------------------------------------------------- callbacks
    def status_timer_callback(self):
        try:
            if self.controller_ is None:
                return
            if self.feedback_:
                if self.ser_ is None:
                    return
                # Drain everything the board sent since the last tick: one byte per
                # 10 ms tick capped the node at ~11 frames/s and let the serial
                # buffer back up behind the board (2026-10-06).
                try:
                    waiting = self.ser_.in_waiting
                    data = self.ser_.read(waiting) if waiting > 0 else b""
                except Exception as exc:
                    self._serial_lost("status_timer_callback", exc)
                    return
                now = monotonic()
                if data:
                    events, notes = self.parser_.feed(data, now)
                    restarted = any(note.startswith("board restart") for note in notes)
                    for note in notes:
                        self.get_logger().warn(f"Charger/gripper: {note}.")  # log: edge (a restart or a gap)
                    for event in events:
                        if isinstance(event, StatusFrame):
                            self.parse_and_publish_data(event, restarted=restarted)
                            restarted = False
                        elif isinstance(event, Ack) and self.parameter_sync_ is not None:
                            self.parameter_sync_.on_ack(event, now)
                else:
                    self.parser_.flush_stale(now)
                self._check_version(now)
                if self.parameter_sync_ is not None:
                    self.parameter_sync_.tick(now)
                    if self.parameter_sync_.take_dirty():
                        self.publish_link_status()
            else:
                # No status stream: report the commanded state, as before.
                gripper_status_msg = GripperStatus()
                gripper_status_msg.gripper_status = (
                    GripperStatus.GRIPPER_STATUS_CLOSED
                    if self.controller_.command == GripperCommandState.COMMAND_CLOSE
                    else GripperStatus.GRIPPER_STATUS_OPEN)
                self.gripper_status_msg_ = gripper_status_msg
                self.gripper_status_pub_.publish(gripper_status_msg)
            if self.controller_.take_dirty():
                self.publish_commanded_state()
        except Exception as exc:
            self._log_callback_error("status_timer_callback", exc)

    # -------------------------------------------------- PX4 thrust setpoint
    def _on_position_setpoint(self, msg: VehicleLocalPositionSetpoint) -> None:
        self.px4_.on_position_setpoint(msg.thrust[2], msg.acceleration[2], monotonic())

    def _setpoint_needed(self, now: float) -> bool:
        """OPEN commanded under the gate while the board does not (yet) report
        OPEN (an operator's OPEN is not rechecked: no setpoint needed)."""
        controller = self.controller_
        return (controller is not None and controller.feedback
                and controller.command == GripperCommandState.COMMAND_OPEN
                and not controller.open_override
                and controller.board_fresh_status(now) != GripperStatus.GRIPPER_STATUS_OPEN)

    def _update_setpoint_subscription(self, now: float, needed: bool = False) -> None:
        if needed or self._setpoint_needed(now):
            self.setpoint_needed_until_ = now + SETPOINT_LINGER_S
        if now <= self.setpoint_needed_until_:
            if self.setpoint_sub_ is None:
                self.setpoint_sub_ = self.create_subscription(
                    VehicleLocalPositionSetpoint, "/fmu/out/vehicle_local_position_setpoint",
                    self._on_position_setpoint, qos_profile_sensor_data)
        elif self.setpoint_sub_ is not None:
            self.destroy_subscription(self.setpoint_sub_)
            self.setpoint_sub_ = None

    def _fresh_px4_for_open(self, *, setpoint: bool = True) -> None:
        """Before an OPEN the board does not allow by itself (it has not
        confirmed OPEN): fresh PX4 samples for the gate, never one left over
        from an earlier decision (the setpoint subscription lingers only
        SETPOINT_LINGER_S; the status and land samples age while this
        request holds the executor). Waits, bounded by PX4_FRESH_WAIT_S in
        total, for a sample of each input older than its fresh age; the gate
        then judges whatever is in hand. ``setpoint``: also PX4's thrust
        setpoint (the flight gate; a bench OPEN needs only status and land)."""
        now = monotonic()
        if self.controller_.board_open_confirmed(now):
            return  # the gate holds without PX4
        if setpoint:
            self._update_setpoint_subscription(now, needed=True)
        deadline = now + PX4_FRESH_WAIT_S
        inputs = [
            (VehicleStatus, "/fmu/out/vehicle_status_v1", self.px4_.status_age, STATUS_FRESH_AGE_S,
             lambda msg: self.px4_.on_vehicle_status(msg.arming_state, monotonic())),
            (VehicleLandDetected, "/fmu/out/vehicle_land_detected", self.px4_.land_age, STATUS_FRESH_AGE_S,
             lambda msg: self.px4_.on_land_detected(
                 msg.landed, msg.maybe_landed, msg.ground_contact, msg.freefall, monotonic())),
        ]
        if setpoint:
            inputs.insert(0, (VehicleLocalPositionSetpoint, "/fmu/out/vehicle_local_position_setpoint",
                              self.px4_.setpoint_age, SETPOINT_FRESH_AGE_S, self._on_position_setpoint))
        for message_type, topic, age_of, fresh_age, take in inputs:
            age = age_of()
            if age is not None and age <= fresh_age:
                continue
            remaining = deadline - monotonic()
            if remaining <= 0.0:
                return
            # The executor is busy with this request: take one sample directly.
            ok, msg = wait_for_message(message_type, self, topic, qos_profile=qos_profile_sensor_data,
                                       time_to_wait=remaining)
            if ok and msg is not None:
                take(msg)

    def send_serial_gripper_cmd_callback(self):
        try:
            if self.controller_ is None:
                return
            # Writes only after a fresh frame, only the commanded state, and
            # withdraws an unconfirmed OPEN when the gate stops holding.
            self.controller_.tick(monotonic())
            self._update_setpoint_subscription(monotonic())
            if not self.controller_.link_up and self.ser_ is not None:
                self._close_serial()
            if self.controller_.take_dirty():
                self.publish_commanded_state()
        except Exception as exc:
            self._log_callback_error("send_serial_gripper_cmd_callback", exc)

    def _periodic_state_callback(self):
        self.publish_commanded_state()
        self.publish_link_status()

    def _check_version(self, now: float) -> None:
        """A board of another protocol version is never driven: report it."""
        problem = None
        if self.parser_.version_mismatch:
            stats = self.parser_.stats
            needed = (f"this driver needs protocol {protocol_version_name(PROTOCOL_VERSION)} "
                      f"(firmware 2.1 or later) and writes nothing to it")
            if stats.v1_frames and stats.other_version is None:
                problem = f"the board sends protocol v1 status frames (firmware v1); {needed}"
            elif stats.other_version == PROTOCOL_VERSION_2_0:
                problem = ("the board runs firmware 2.0 (protocol 2.0, single-byte open and close, "
                           f"which a lost frame byte could trigger); flash firmware 2.1: {needed}")
            elif stats.other_version is not None:
                problem = (f"the board sends protocol version 0x{stats.other_version:02X} status frames; "
                           f"{needed}")
            else:
                problem = f"the board sends status frames of an unknown protocol version; {needed}"
        if self.controller_ is not None and self.controller_.link_problem != problem:
            self.controller_.link_problem = problem
            self.controller_.dirty = True
            if problem:
                self.get_logger().error(f"Charger/gripper: {problem}.")  # log: edge (version mismatch)
            else:
                self.get_logger().info(  # log: edge
                    f"Charger/gripper: protocol {protocol_version_name(PROTOCOL_VERSION)} frames received.")
            self.publish_link_status()

    def _link_state(self, now: float) -> tuple[int, str]:
        if self.ser_ is None:
            return BoardLinkStatus.LINK_DISCONNECTED, "the serial port is not open"
        if self.parser_.version_mismatch:
            return BoardLinkStatus.LINK_VERSION_MISMATCH, self.controller_.link_problem or "protocol version mismatch"
        last = self.parser_.last_status_time
        if last is None:
            return BoardLinkStatus.LINK_WAITING, "no valid status frame since the port opened"
        if now - last > PARAMETER_WRITE_FRAME_MAX_AGE_S:
            return BoardLinkStatus.LINK_WAITING, f"the last valid status frame is {now - last:.1f} s old"
        return BoardLinkStatus.LINK_OK, "status frames arrive"

    def publish_link_status(self):
        try:
            if self.controller_ is None or not self.active_ or not self.feedback_:
                return
            now = monotonic()
            state, message = self._link_state(now)
            stats = self.parser_.stats
            msg = BoardLinkStatus()
            msg.stamp = self.get_clock().now().to_msg()
            msg.protocol_version = PROTOCOL_VERSION
            msg.link_state = state
            msg.link_message = message
            last = self.parser_.last_status_time
            msg.last_frame_age_s = -1.0 if last is None else float(now - last)
            msg.status_frames = stats.status_frames
            msg.acks = stats.acks
            msg.lost_frames = stats.lost_frames
            msg.bad_checksum = stats.bad_checksum
            msg.bad_end = stats.bad_end
            msg.truncated = stats.truncated
            msg.wrong_version = stats.wrong_version
            msg.v1_frames = stats.v1_frames
            msg.skipped_bytes = stats.skipped_bytes
            msg.board_restarts = stats.board_restarts
            sync = self.parameter_sync_
            states = {STATE_SYNCING: BoardLinkStatus.PARAMETERS_SYNCING, STATE_IN_SYNC: BoardLinkStatus.PARAMETERS_IN_SYNC,
                      STATE_DEFERRED: BoardLinkStatus.PARAMETERS_DEFERRED, STATE_DEGRADED: BoardLinkStatus.PARAMETERS_DEGRADED}
            msg.parameter_state = BoardLinkStatus.PARAMETERS_UNKNOWN if sync is None else states.get(
                sync.state, BoardLinkStatus.PARAMETERS_UNKNOWN)
            msg.parameter_message = "" if sync is None else sync.message
            msg.defaults_in_effect = bool(sync is not None and sync.defaults_in_effect)
            desired = (sync.desired if sync is not None else None) or {}
            effective = sync.effective if sync is not None else {}
            msg.desired_threshold_high = int(desired.get(THRESHOLD_HIGH.id, -1))
            msg.desired_threshold_low = int(desired.get(THRESHOLD_LOW.id, -1))
            msg.desired_charger_power_threshold = int(desired.get(CHARGER_POWER_THRES.id, -1))
            msg.effective_threshold_high = int(-1 if effective.get(THRESHOLD_HIGH.id) is None else effective[THRESHOLD_HIGH.id])
            msg.effective_threshold_low = int(-1 if effective.get(THRESHOLD_LOW.id) is None else effective[THRESHOLD_LOW.id])
            msg.effective_charger_power_threshold = int(
                -1 if effective.get(CHARGER_POWER_THRES.id) is None else effective[CHARGER_POWER_THRES.id])
            if sync is not None:
                msg.parameter_frames_sent = sync.frames_sent
                msg.parameter_acks_unsolicited = sync.acks_unsolicited
                msg.parameter_acks_malformed = sync.acks_malformed
                msg.parameter_syncs_completed = sync.syncs_completed
                msg.parameter_syncs_failed = sync.syncs_failed
            self.link_status_pub_.publish(msg)
            self._publish_diagnostics(msg)
        except Exception as exc:
            self._log_callback_error("publish_link_status", exc)

    def _publish_diagnostics(self, link: BoardLinkStatus) -> None:
        status = DiagnosticStatus()
        status.name = f"{self.get_fully_qualified_name()}: board link"
        status.hardware_id = "magnetic charger/gripper board"
        if link.link_state == BoardLinkStatus.LINK_VERSION_MISMATCH or (
                link.link_state != BoardLinkStatus.LINK_OK and self.ser_ is None):
            status.level = DiagnosticStatus.ERROR
        elif link.link_state != BoardLinkStatus.LINK_OK or link.parameter_state == BoardLinkStatus.PARAMETERS_DEGRADED:
            status.level = DiagnosticStatus.WARN
        else:
            status.level = DiagnosticStatus.OK
        status.message = link.link_message if link.link_state != BoardLinkStatus.LINK_OK else (
            link.parameter_message or "ok")
        frame = self.last_board_frame_
        values = {
            "status_frames": link.status_frames, "lost_frames": link.lost_frames,
            "bad_checksum": link.bad_checksum, "bad_end": link.bad_end, "truncated": link.truncated,
            "wrong_version": link.wrong_version, "v1_frames": link.v1_frames,
            "board_restarts": link.board_restarts, "last_frame_age_s": f"{link.last_frame_age_s:.2f}",
            "parameters": link.parameter_message,
            "threshold_high (desired/in force)": f"{link.desired_threshold_high}/{link.effective_threshold_high}",
            "threshold_low (desired/in force)": f"{link.desired_threshold_low}/{link.effective_threshold_low}",
            "charger_power_threshold (desired/in force)":
                f"{link.desired_charger_power_threshold}/{link.effective_charger_power_threshold}",
        }
        if frame is not None:
            values.update({
                "sensed_current_raw": frame.sensed_current_raw, "po_phase_high": frame.po_phase_high,
                "defaults_in_effect": frame.defaults_in_effect, "frame_counter": frame.counter,
            })
        status.values = [KeyValue(key=key, value=str(value)) for key, value in values.items()]
        array = DiagnosticArray()
        array.header.stamp = link.stamp
        array.status = [status]
        self.diagnostics_pub_.publish(array)

    def publish_commanded_state(self):
        try:
            if self.controller_ is None or not self.active_:
                return
            now_mono = monotonic()
            now = self.get_clock().now()
            state = self.controller_.state(now_mono)
            msg = GripperCommandState()
            msg.stamp = now.to_msg()
            msg.command = state.command
            if state.last_command_time is not None:
                # Not before 0: with use_sim_time the ROS clock is 0 until /clock arrives.
                age_ns = int(max(0.0, now_mono - state.last_command_time) * 1e9)
                msg.last_command_time = Time(
                    nanoseconds=max(0, now.nanoseconds - age_ns), clock_type=now.clock_type).to_msg()
            msg.board_status = state.board_status
            msg.board_frame_age_s = float(state.board_frame_age_s)
            msg.last_refusal_reason = state.last_refusal_reason
            self.gripper_commanded_pub_.publish(msg)
        except Exception as exc:
            self._log_callback_error("publish_commanded_state", exc)

    def parse_and_publish_data(self, frame: StatusFrame, *, restarted: bool = False):
        now_mono = monotonic()
        self.last_board_frame_ = frame
        battery_voltage = self.battery_voltage_average_.add(frame.battery_voltage_x100)
        charging_power = self.charging_power_average_.add(frame.charging_power_x10)
        charger_status = frame.charger_status
        charger_operating_mode = frame.operating_mode
        gripper_status = frame.gripper_status

        board_msg = BoardStatus()
        board_msg.stamp = self.get_clock().now().to_msg()
        board_msg.protocol_version = PROTOCOL_VERSION
        board_msg.frame_counter = frame.counter
        board_msg.battery_voltage_v = frame.battery_voltage_x100 / 100.0
        board_msg.charging_power_w = frame.charging_power_x10 / 10.0
        board_msg.charger_status = charger_status
        board_msg.operating_mode = charger_operating_mode
        board_msg.gripper_status = gripper_status
        board_msg.sensed_current_raw = frame.sensed_current_raw
        board_msg.flags = frame.flags
        board_msg.po_phase_high = frame.po_phase_high
        board_msg.defaults_in_effect = frame.defaults_in_effect
        self.board_status_pub_.publish(board_msg)
        if self.parameter_sync_ is not None:
            self.parameter_sync_.on_status(frame, now_mono, board_restarted=restarted)

        # The commanded state follows the board first (adoption, withdrawal).
        self.controller_.board_frame(gripper_status, monotonic())

        battery_voltage_msg = Float32()
        battery_voltage_msg.data = battery_voltage / 100.0

        charging_power_msg = Float32()
        charging_power_msg.data = charging_power / 10.0

        charger_status_msg = ChargerStatus()
        if charger_status in (ChargerStatus.CHARGER_STATUS_DISABLED, ChargerStatus.CHARGER_STATUS_CHARGING,
                              ChargerStatus.CHARGER_STATUS_FULLY_CHARGED):
            charger_status_msg.charger_status = charger_status
        else:
            self._warn_unknown_value("charger status", charger_status)
            charger_status_msg.charger_status = charger_status

        charger_operating_mode_msg = ChargerOperatingMode()
        if charger_operating_mode in (ChargerOperatingMode.OPERATING_MODE_OPEN, ChargerOperatingMode.OPERATING_MODE_1,
                                      ChargerOperatingMode.OPERATING_MODE_2, ChargerOperatingMode.OPERATING_MODE_3,
                                      ChargerOperatingMode.OPERATING_MODE_4, ChargerOperatingMode.OPERATING_MODE_5,
                                      ChargerOperatingMode.OPERATING_MODE_6, ChargerOperatingMode.OPERATING_MODE_7,
                                      ChargerOperatingMode.OPERATING_MODE_8):
            charger_operating_mode_msg.operating_mode = charger_operating_mode
        else:
            self._warn_unknown_value("charger operating mode", charger_operating_mode)
            charger_operating_mode_msg.operating_mode = charger_operating_mode

        gripper_status_msg = GripperStatus()
        if gripper_status not in (GripperStatus.GRIPPER_STATUS_OPEN, GripperStatus.GRIPPER_STATUS_CLOSED):
            self._warn_unknown_value("gripper status", gripper_status)
        gripper_status_msg.gripper_status = gripper_status

        self.gripper_status_msg_ = gripper_status_msg

        self.battery_voltage_pub_.publish(battery_voltage_msg)
        self.charging_power_pub_.publish(charging_power_msg)
        self.charger_status_pub_.publish(charger_status_msg)
        self.charger_operating_mode_pub_.publish(charger_operating_mode_msg)
        self.gripper_status_pub_.publish(gripper_status_msg)

    def gripper_command_srv_callback(self, request: GripperCommand.Request, response: GripperCommand.Response):
        try:
            command = {
                GripperCommand.Request.GRIPPER_COMMAND_OPEN: "open",
                GripperCommand.Request.GRIPPER_COMMAND_CLOSE: "close",
            }.get(request.gripper_command, str(request.gripper_command))
            # Set only by the GUI's Open and Close (through the Runtime API).
            operator_override = bool(getattr(request, "operator_override", False))
            self.get_logger().info(
                f"Received gripper command: {command}{' (operator override, GUI)' if operator_override else ''}")
            if self.controller_ is None:
                response.gripper_command_response = RESPONSE_ERROR
                response.message = "the charger/gripper node is not configured"
                return response
            if command == "open" and not operator_override and self.controller_.ready():
                self._fresh_px4_for_open()
            code, message = self.controller_.request(command, monotonic(), operator_override=operator_override)
            self._update_setpoint_subscription(monotonic())
            if not self.controller_.link_up:
                self._close_serial()
            response.gripper_command_response = code
            response.message = message
            self.publish_commanded_state()
            self.controller_.take_dirty()
        except Exception as exc:
            self._log_callback_error("gripper_command_srv_callback", exc)
            response.gripper_command_response = RESPONSE_ERROR
            response.message = f"{type(exc).__name__}: {exc}"
        return response

    def bench_open_srv_callback(self, request: GripperBenchOpen.Request, response: GripperBenchOpen.Response):
        try:
            requested_by = request.requested_by or "unknown"
            self.get_logger().warn(f"Bench OPEN requested by {requested_by}.")
            if request.confirmation != GripperBenchOpen.Request.CONFIRMATION:
                response.response = RESPONSE_REFUSED
                response.message = "bench OPEN refused: the confirmation does not match"
                self.get_logger().error(response.message)
                return response
            if self.controller_ is None:
                response.response = RESPONSE_ERROR
                response.message = "the charger/gripper node is not configured"
                return response
            if self.controller_.ready():
                self._fresh_px4_for_open(setpoint=False)
            now = monotonic()
            context = None if self.bench_interlock_ is None else self.bench_interlock_.problem(now)
            code, message = self.controller_.bench_open(context, now)
            if code == 0:
                self.get_logger().error(
                    f"BENCH OVERRIDE by {requested_by}: OPEN commanded on a disarmed, landed aircraft "
                    "(bench_open).")
            if not self.controller_.link_up:
                self._close_serial()
            response.response = code
            response.message = message
            self.publish_commanded_state()
            self.controller_.take_dirty()
        except Exception as exc:
            self._log_callback_error("bench_open_srv_callback", exc)
            response.response = RESPONSE_ERROR
            response.message = f"{type(exc).__name__}: {exc}"
        return response


def main():
    if SIMULATION:
        DEBUG_PORT = int(os.environ.get('CHARGER_GRIPPER_DEBUG_PORT', 0))

        if DEBUG_PORT > 0:
            try:
                import debugpy
                debugpy.listen(
                    (
                        'localhost',
                        DEBUG_PORT
                    )
                )
                print("Listening for debugger on port " + str(DEBUG_PORT))
            except (ImportError, RuntimeError) as exc:
                print(f"Skipping debugger listener on port {DEBUG_PORT}: {exc}")

    rclpy.init(args=sys.argv)

    node = ChargerGripperNode()

    node.get_logger().info("Charger gripper node started.")

    try:
        rclpy.spin(node)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    except KeyboardInterrupt:
        del node

if __name__ == '__main__':
    main()
