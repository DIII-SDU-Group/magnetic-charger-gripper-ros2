# magnetic-charger-gripper-ros2

ROS 2 (Jazzy) driver for the magnetic charger/gripper board of a power-line
drone: a gripper that latches the aircraft onto a conductor and a charger that
charges the aircraft's battery from the line. It was written for the
[III-Drone](https://github.com/DIII-SDU-Group/III-Drone-ros2-ws) stack and is
usable on its own with any PX4-based aircraft.

| Package | What it holds |
|---------|---------------|
| `magnetic_charger_gripper_interfaces` | Messages and services: `GripperStatus`, `ChargerStatus`, `ChargerOperatingMode`, `GripperCommandState`, `GripperCommand`, `GripperBenchOpen`. |
| `magnetic_charger_gripper` | The driver: a Python lifecycle node (`charger_gripper_node.py`), the serial protocol, the OPEN gate, the bench interlock hook and a fake board for tests. |
| `magnetic_charger_gripper_sim` | A simulated board for Gazebo and PX4 SITL (`sim_charger_gripper_node`) with the same topics, services and rules. |

The board's serial protocol is in [PROTOCOL.md](PROTOCOL.md).

## Safety rules

After a cable landing the aircraft hangs **disarmed** under the line, held only
by the gripper. The driver is the single choke point for every command to the
board and keeps that hold:

- **Nothing is written before the board reports.** After the port opens or
  reopens, no byte is written until a valid status frame arrives. The first
  frame since the node was configured sets the commanded state: closed gives
  close, open gives open. Configure, activate, deactivate, cleanup, shutdown
  and error transitions write nothing, so a restart never opens a latched
  gripper.
- **Serial errors keep the node alive.** On a read or write error the port is
  closed and reopened every second; a port silent for 5 s is reopened too.
  Writing resumes only after a fresh frame.
- **CLOSE (arm) is always accepted.**
- **The OPEN gate.** OPEN is refused (`GRIPPER_COMMAND_RESPONSE_REFUSED` with a
  message naming the failed condition) unless
  1. the board reports open in two consecutive frames over a board period, the
     last at most 2.5 s old, or
  2. PX4 reports the aircraft in flight with upward thrust, from fresh samples:
     armed (`/fmu/out/vehicle_status_v1`), not landed, maybe landed, in ground
     contact or free fall (`/fmu/out/vehicle_land_detected`), and an upward
     thrust setpoint of at least 0.15 and at least 70 % of PX4's own hover
     thrust (`/fmu/out/vehicle_local_position_setpoint`, subscribed only while
     an OPEN is being decided or awaits the board's confirmation), or
  3. the bench override's window is open.
- **An accepted OPEN the board has not confirmed is withdrawn** (back to
  CLOSE) as soon as the gate stops holding, and reported when the board does
  not report open within 2.5 s.
- **The operator's override** (`GripperCommand.operator_override`, for an
  operator's explicit Open or Close only) skips the gate with a WARN naming
  what it overrode; an overridden OPEN stays commanded until a CLOSE.
- The node never commands OPEN on its own initiative.

The board's closed flag is derived from sensed current (PROTOCOL.md):
consumers must debounce and verify a latch before relying on it.

## Topics and services

All in the node's namespace, `/payload/charger_gripper` by default (node
`/payload/charger_gripper/charger_gripper`):

| Name | Type | QoS |
|------|------|-----|
| `gripper_status` | `GripperStatus` | best effort (simulated: reliable) |
| `charger_status` | `ChargerStatus` | best effort |
| `charger_operating_mode` | `ChargerOperatingMode` | best effort |
| `battery_voltage` | `std_msgs/Float32` (V, averaged) | best effort |
| `charging_power` | `std_msgs/Float32` (W, averaged) | best effort |
| `gripper_commanded` | `GripperCommandState` | reliable, transient local, on change and every 1 s |
| `gripper_command` | `GripperCommand` (service) | |
| `bench_open` | `GripperBenchOpen` (service) | |

## Parameters

The board parameters have absolute names under `/payload/charger_gripper/`, so
an integrator's parameter server can manage them by name. All are read when
the node configures.

| Parameter | Default | Meaning |
|-----------|---------|---------|
| `gripper_command_only` | `false` | no status stream: the commanded state stands in for the board's |
| `gripper_command_interface` | `serial` | `serial` or `gpio` (a Raspberry Pi pin through the pigpio daemon) |
| `gripper_open_command`, `gripper_close_command` | `0`, `1` | command bytes (GPIO: 0 low, else high) |
| `charger_gripper_serial_port` | `/dev/ttyACM0` | serial device (a udev symlink is recommended) |
| `charger_gripper_serial_baudrate` | `115200` | |
| `charger_gripper_serial_timeout` | `0.1` | seconds, at least 0.01 |
| `gripper_command_serial_period_ms` | `500` | resend period of the commanded state |
| `charger_gripper_rpi_gpio_pin` | `17` | GPIO pin |
| `status_timer_period_ms` | `100` | serial read period |
| `status_message_first_byte`, `status_message_last_byte`, `status_message_length` | `250`, `252`, `9` | framing |
| `status_message_*_index`, `status_message_*_length` | PROTOCOL.md layout | field positions |
| `battery_voltage_avg_filter_size`, `charging_power_avg_filter_size` | `5`, `3` | moving-average windows (frames) |

Plus `bench_interlock` (relative name, default `""`), below. Environment:
`CHARGER_GRIPPER_LOG_LEVEL` sets the log level; `SIMULATION=true` runs the
node without hardware (no serial port, no status feedback).

```bash
ros2 run magnetic_charger_gripper charger_gripper_node.py --ros-args \
  -p /payload/charger_gripper/charger_gripper_serial_port:=/dev/ttyACM0
ros2 lifecycle set /payload/charger_gripper/charger_gripper configure
ros2 lifecycle set /payload/charger_gripper/charger_gripper activate
```

## Bench override and the bench interlock

`bench_open` opens the gripper once while the aircraft is disarmed on the
ground (a bench test with a test conductor latched), after the caller sends
the exact confirmation phrase `GripperBenchOpen.Request.CONFIRMATION`. The
driver refuses it while PX4 does not report the aircraft disarmed and landed,
after a latch while armed (a cable landing) until a ground disarm with the
gripper open, and whenever the **bench interlock** reports a problem. It
writes OPEN for at most 3 s while the board still reports closed.

An integrating stack adds its own refusals (for example: its state estimate
puts the aircraft on the cable, or a cable mission is running) as a bench
interlock, loaded when the node configures:

- driver: `bench_interlock:="my_package.my_module:MyInterlock"`, a subclass of
  `magnetic_charger_gripper.bench_interlock.BenchInterlock`
  ([bench_interlock.py](magnetic_charger_gripper/magnetic_charger_gripper/bench_interlock.py));
- simulated board: `bench_interlock:="my_package/MyInterlock"`, a pluginlib
  plugin of `magnetic_charger_gripper_sim::BenchInterlock`
  ([bench_interlock.hpp](magnetic_charger_gripper_sim/include/magnetic_charger_gripper_sim/bench_interlock.hpp)).

An interlock that cannot be loaded fails the configure transition.

## Simulated board

`magnetic_charger_gripper_sim sim_charger_gripper_node` is a lifecycle node
with the driver's topics, services, OPEN gate, operator override and bench
override (`gripper_safety.hpp` mirrors the driver's rules). It publishes the
board status at `status_publish_rate_hz` (1 Hz), models charging into PX4's
simulated battery (`/fmu/out/battery_status` in, `/fmu/in/sim_battery_charge`
out) and publishes `sim_state` and `px4_battery_source_fresh` for diagnosis.

The gripper itself is a Gazebo model (a system plugin of the integrating
stack's aircraft model). The node talks to it over gz-transport
`gz.msgs.StringMsg`:

- **Gazebo latch protocol.** Commands on `gz_command_topic`
  (`/sim/charger_gripper/command`): `armed` (close) and `open`. State on
  `gz_state_topic` (`/sim/charger_gripper/state`), at least every
  `gz_state_timeout_s`: `key=value` pairs separated by `;`, with `armed=0|1`,
  `triggered=0|1`, `latched=0|1` and `conductor=<id>`; other keys are logged.
  A status counts as a board frame only while the Gazebo state is fresh.

`fault_false_latch` (set at run time, `""` off) reproduces a board that
reports closed while the gripper only touched the conductor:
`flicker:<pattern>` (for example `flicker:1010`) drops the Gazebo latch at
its first latch and reports the pattern, one character per frame, with the
charger disabled; `held` drops the latch but keeps reporting closed and
charging. The fault lasts until the next CLOSE request or an OPEN
([false_latch_fault.hpp](magnetic_charger_gripper_sim/include/magnetic_charger_gripper_sim/false_latch_fault.hpp)).

## Building and testing

```bash
colcon build --packages-up-to magnetic_charger_gripper magnetic_charger_gripper_sim
colcon test --packages-select magnetic_charger_gripper_interfaces magnetic_charger_gripper magnetic_charger_gripper_sim
```

Dependencies: ROS 2 Jazzy, `px4_msgs`, `pyserial`, `pluginlib`, Gazebo
Harmonic's gz-transport and gz-msgs (simulated board only), optionally
`pigpio` (GPIO interface). The node tests take a coordinated ROS domain of
their own (`domain_coordinator`; `test/conftest.py`).
`magnetic_charger_gripper.testing.FakeBoard` emulates the board on a
pseudo-terminal for tests of stacks that integrate the driver.

## License

MIT, see [LICENSE](LICENSE).
