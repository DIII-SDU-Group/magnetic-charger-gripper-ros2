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
  (magnetic_charger_gripper.bench_interlock).

Parameters are plain ROS parameters with absolute names under
``/payload/charger_gripper/`` (README.md lists them); they are read when the
node configures.
"""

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
from rclpy.duration import Duration

from std_msgs.msg import Float32

from magnetic_charger_gripper_interfaces.msg import (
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
from magnetic_charger_gripper.protocol import (
    FrameLayout,
    MovingAverage,
    parse_status_frame,
    take_status_frames,
)

from threading import Thread
from time import monotonic, sleep
import traceback

import serial
import os
import sys
import gc

SIMULATION = os.environ.get('SIMULATION', 'false').lower() == 'true'

# Reopen a lost or closed serial port this often (nothing is written until
# the board reports again).
SERIAL_RECONNECT_PERIOD_S = 1.0
# An open port without a status frame for this long is closed and reopened
# (a wedged adapter); nothing is written until the board reports again.
SERIAL_SILENCE_REOPEN_S = 5.0
# An OPEN request waits at most this long for PX4's thrust setpoint when it
# is not subscribed yet; the subscription stays this long after it is needed.
SETPOINT_WAIT_S = 1.0
SETPOINT_LINGER_S = 5.0
# GripperCommandState is republished at least this often.
COMMANDED_STATE_PERIOD_S = 1.0
# Log the same callback error at most this often.
ERROR_LOG_PERIOD_S = 5.0

# The parameters' namespace (absolute names, so an integrator's parameter
# server can manage them by name).
PARAMETER_PREFIX = "/payload/charger_gripper/"
GRIPPER_COMMAND_INTERFACES = ("serial", "gpio")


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

        self.simulation_ = True if os.getenv("SIMULATION", "false").lower() == "true" else False

        # Logging of the status stream (10 Hz): an unknown status value is
        # warned once per value; discarded frames once per 5 s with a count.
        self._warned_values: set[tuple[str, int]] = set()
        self._discarded_frames = 0
        self._discarded_logged_at: float | None = None

        self.get_logger().info("Simulation: {}".format(self.simulation_))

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

        # The OPEN gate's inputs. PX4's uXRCE-DDS topics are best effort.
        self.px4_ = Px4State()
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
        self.declare_parameter("/payload/charger_gripper/gripper_command_only", False)
        self.declare_parameter("/payload/charger_gripper/gripper_command_interface", "serial")
        self.declare_parameter("/payload/charger_gripper/gripper_open_command", 0)
        self.declare_parameter("/payload/charger_gripper/gripper_close_command", 1)
        self.declare_parameter("/payload/charger_gripper/charger_gripper_serial_port", "/dev/ttyACM0")
        self.declare_parameter("/payload/charger_gripper/charger_gripper_serial_baudrate", 115200)
        self.declare_parameter("/payload/charger_gripper/charger_gripper_serial_timeout", 0.1)
        self.declare_parameter("/payload/charger_gripper/gripper_command_serial_period_ms", 500)
        self.declare_parameter("/payload/charger_gripper/charger_gripper_rpi_gpio_pin", 17)
        self.declare_parameter("/payload/charger_gripper/status_timer_period_ms", 100)
        self.declare_parameter("/payload/charger_gripper/status_message_first_byte", 250)
        self.declare_parameter("/payload/charger_gripper/status_message_last_byte", 252)
        self.declare_parameter("/payload/charger_gripper/status_message_length", 9)
        self.declare_parameter("/payload/charger_gripper/status_message_battery_voltage_start_index", 1)
        self.declare_parameter("/payload/charger_gripper/status_message_battery_voltage_length", 2)
        self.declare_parameter("/payload/charger_gripper/status_message_charging_power_start_index", 3)
        self.declare_parameter("/payload/charger_gripper/status_message_charging_power_length", 2)
        self.declare_parameter("/payload/charger_gripper/status_message_charger_status_index", 5)
        self.declare_parameter("/payload/charger_gripper/status_message_charger_operating_mode_index", 6)
        self.declare_parameter("/payload/charger_gripper/status_message_gripper_status_index", 7)
        self.declare_parameter("/payload/charger_gripper/battery_voltage_avg_filter_size", 5)
        self.declare_parameter("/payload/charger_gripper/charging_power_avg_filter_size", 3)

    def _parameter_problem(self) -> str | None:
        """Why the configured parameters cannot work, or None."""
        interface = self.get_parameter("/payload/charger_gripper/gripper_command_interface").value
        if interface not in GRIPPER_COMMAND_INTERFACES:
            return f"invalid gripper command interface {interface!r} (serial or gpio)"
        minimums = (
            ("charger_gripper_serial_timeout", 0.01,
             self.get_parameter("/payload/charger_gripper/charger_gripper_serial_timeout").value),
            ("gripper_command_serial_period_ms", 1,
             self.get_parameter("/payload/charger_gripper/gripper_command_serial_period_ms").value),
            ("charger_gripper_rpi_gpio_pin", 0,
             self.get_parameter("/payload/charger_gripper/charger_gripper_rpi_gpio_pin").value),
            ("status_timer_period_ms", 1,
             self.get_parameter("/payload/charger_gripper/status_timer_period_ms").value),
            ("battery_voltage_avg_filter_size", 1,
             self.get_parameter("/payload/charger_gripper/battery_voltage_avg_filter_size").value),
            ("charging_power_avg_filter_size", 1,
             self.get_parameter("/payload/charger_gripper/charging_power_avg_filter_size").value),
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

            self.gripper_command_only_ = self.get_parameter("/payload/charger_gripper/gripper_command_only").value or self.simulation_
            self.gripper_command_interface_ = self.get_parameter("/payload/charger_gripper/gripper_command_interface").value
            self.gripper_open_command_ = self.get_parameter("/payload/charger_gripper/gripper_open_command").value
            self.gripper_close_command_ = self.get_parameter("/payload/charger_gripper/gripper_close_command").value

            self.charger_gripper_serial_port_ = self.get_parameter("/payload/charger_gripper/charger_gripper_serial_port").value
            self.charger_gripper_serial_baudrate_ = self.get_parameter("/payload/charger_gripper/charger_gripper_serial_baudrate").value
            self.charger_gripper_serial_timeout_ = self.get_parameter("/payload/charger_gripper/charger_gripper_serial_timeout").value
            self.gripper_command_serial_period_ms_ = self.get_parameter("/payload/charger_gripper/gripper_command_serial_period_ms").value
            self.charger_gripper_rpi_gpio_pin_ = self.get_parameter("/payload/charger_gripper/charger_gripper_rpi_gpio_pin").value
            self.status_timer_period_ms_ = self.get_parameter("/payload/charger_gripper/status_timer_period_ms").value

            # The board's status stream is the gripper's feedback.
            self.feedback_ = not self.gripper_command_only_ and not self.simulation_
            # The serial port carries the status stream, the commands, or both.
            self.uses_serial_ = not self.simulation_ and (
                self.gripper_command_interface_ == "serial" or self.feedback_)

            if self.feedback_:
                self.status_message_first_byte_ = self.get_parameter("/payload/charger_gripper/status_message_first_byte").value
                self.status_message_last_byte_ = self.get_parameter("/payload/charger_gripper/status_message_last_byte").value
                self.status_message_length_ = self.get_parameter("/payload/charger_gripper/status_message_length").value
                self.frame_layout_ = FrameLayout(
                    battery_voltage_start_index=self.get_parameter("/payload/charger_gripper/status_message_battery_voltage_start_index").value,
                    battery_voltage_length=self.get_parameter("/payload/charger_gripper/status_message_battery_voltage_length").value,
                    charging_power_start_index=self.get_parameter("/payload/charger_gripper/status_message_charging_power_start_index").value,
                    charging_power_length=self.get_parameter("/payload/charger_gripper/status_message_charging_power_length").value,
                    charger_status_index=self.get_parameter("/payload/charger_gripper/status_message_charger_status_index").value,
                    charger_operating_mode_index=self.get_parameter("/payload/charger_gripper/status_message_charger_operating_mode_index").value,
                    gripper_status_index=self.get_parameter("/payload/charger_gripper/status_message_gripper_status_index").value,
                )
                # The board sends instantaneous values; the averages are the driver's.
                self.battery_voltage_average_ = MovingAverage(self.get_parameter("/payload/charger_gripper/battery_voltage_avg_filter_size").value)
                self.charging_power_average_ = MovingAverage(self.get_parameter("/payload/charger_gripper/charging_power_avg_filter_size").value)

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

            self.received_data_ = bytearray()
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
            )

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
                    SERIAL_RECONNECT_PERIOD_S, self._serial_reconnect_callback)
            elif self.simulation_:
                self.get_logger().info("ChargerGripperNode.on_activate(): Simulation mode. Not opening serial port.")
                self.controller_.link_opened(monotonic())

            if self.gripper_command_interface_ == "gpio" and not self.simulation_:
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

            if not self.simulation_:
                # Resends the commanded state (serial) / level (GPIO), only
                # after a fresh frame, and withdraws an unconfirmed OPEN.
                self.get_logger().info("ChargerGripperNode.on_activate(): Starting gripper command timer.")
                self.serial_gripper_cmd_timer_ = self.create_timer(
                    timer_period_sec=self.gripper_command_serial_period_ms_ / 1000.0,
                    callback=self.send_serial_gripper_cmd_callback
                )

            self.status_timer_ = self.create_timer(
                self.status_timer_period_ms_ / 1000,
                self.status_timer_callback
            )
            self.commanded_state_timer_ = self.create_timer(
                COMMANDED_STATE_PERIOD_S, self.publish_commanded_state)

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

    def _note_discarded_frames(self, dropped: int) -> None:
        """Frames with a wrong last byte: one WARN per 5 s with the running count."""
        self._discarded_frames += dropped
        now = monotonic()
        if self._discarded_logged_at is not None and now - self._discarded_logged_at < 5.0:
            return
        self._discarded_logged_at = now
        self.get_logger().warn(  # log: throttled 5 s
            f"Received wrong status message last byte: {self._discarded_frames} frame(s) discarded so far.")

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
        self.received_data_ = bytearray()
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
                    f"no status frame for {now - last:.1f} s; reopening the serial port", now)
            self._open_serial()
            self.get_logger().info("ChargerGripperNode: serial port reopened.")  # log: edge (the port was reopened)
            self.publish_commanded_state()
        except Exception as exc:
            self._log_callback_error("_serial_reconnect_callback", exc)

    def _write_gripper_command(self, command: str) -> None:
        """The controller's writer; raises on an I/O error."""
        value = self.gripper_open_command_ if command == "open" else self.gripper_close_command_
        if self.simulation_:
            return
        if self.gripper_command_interface_ == "gpio":
            if self.pi_gpio_ is None:
                raise RuntimeError("pigpio is not connected")
            level = 0 if value == 0x00 else 1
            # Set the level before switching the pin to output: no glitch.
            self.pi_gpio_.write(self.charger_gripper_rpi_gpio_pin_, level)
            if not self.gpio_output_set_:
                self.pi_gpio_.set_mode(self.charger_gripper_rpi_gpio_pin_, self.pigpio_.OUTPUT)
                self.gpio_output_set_ = True
            return
        if self.ser_ is None:
            raise RuntimeError("serial port is not open")
        self.ser_.write(bytes([value]))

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
                if data:
                    frames, dropped = take_status_frames(
                        self.received_data_, data, self.status_message_first_byte_,
                        self.status_message_last_byte_, self.status_message_length_)
                    if dropped:
                        self._note_discarded_frames(dropped)
                    for frame in frames:
                        self.parse_and_publish_data(frame)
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

    def _fresh_setpoint_for_open(self) -> None:
        """Before deciding an OPEN the board does not allow by itself: a fresh PX4 thrust setpoint."""
        now = monotonic()
        if self.controller_.board_fresh_status(now) == GripperStatus.GRIPPER_STATUS_OPEN:
            return
        self._update_setpoint_subscription(now, needed=True)
        if self.px4_.setpoint_time is not None and now - self.px4_.setpoint_time <= 0.2:
            return
        # The executor is busy with this request: take one sample directly.
        ok, msg = wait_for_message(
            VehicleLocalPositionSetpoint, self, "/fmu/out/vehicle_local_position_setpoint",
            qos_profile=qos_profile_sensor_data, time_to_wait=SETPOINT_WAIT_S)
        if ok and msg is not None:
            self._on_position_setpoint(msg)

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
                msg.last_command_time = (
                    now - Duration(seconds=max(0.0, now_mono - state.last_command_time))).to_msg()
            msg.board_status = state.board_status
            msg.board_frame_age_s = float(state.board_frame_age_s)
            msg.last_refusal_reason = state.last_refusal_reason
            self.gripper_commanded_pub_.publish(msg)
        except Exception as exc:
            self._log_callback_error("publish_commanded_state", exc)

    def parse_and_publish_data(self, frame: bytes):
        fields = parse_status_frame(frame, self.frame_layout_)
        battery_voltage = self.battery_voltage_average_.add(fields.battery_voltage_raw)
        charging_power = self.charging_power_average_.add(fields.charging_power_raw)
        charger_status = fields.charger_status
        charger_operating_mode = fields.charger_operating_mode
        gripper_status = fields.gripper_status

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
                self._fresh_setpoint_for_open()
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
