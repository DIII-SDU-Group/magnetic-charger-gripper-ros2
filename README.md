# magnetic-charger-gripper-ros2

ROS 2 (Jazzy) driver for the magnetic charger/gripper board of a power-line
drone: a gripper that latches the aircraft onto a conductor and a charger that
charges the aircraft's battery from the line. It was written for the
[III-Drone](https://github.com/DIII-SDU-Group/III-Drone-ros2-ws) stack and is
usable on its own with any PX4-based aircraft.

| Package | What it holds |
|---------|---------------|
| `magnetic_charger_gripper_interfaces` | Messages and services: `GripperStatus`, `ChargerStatus`, `ChargerOperatingMode`, `GripperCommandState`, `BoardStatus`, `BoardLinkStatus`, `GripperCommand`, `GripperBenchOpen`. |
| `magnetic_charger_gripper` | The driver: a Python lifecycle node (`charger_gripper_node.py`), the serial protocol 2.1 (`protocol.py`), the board parameters (`board_parameters.py`), the OPEN gate, the bench interlock hook and a fake protocol 2.1 board for tests (`testing.FakeBoard`). |
| `magnetic_charger_gripper_sim` | A simulated board for Gazebo and PX4 SITL (`sim_charger_gripper_board`) that speaks protocol 2.1 on a pseudo-terminal, so the real driver runs against it unchanged. |

The board's serial protocol (2.1, board firmware 2.1 or later; the driver
speaks no other) is in [PROTOCOL.md](PROTOCOL.md).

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

  Unless the board has confirmed OPEN, an OPEN request (and a bench OPEN, for
  the status and land samples) is judged on fresh PX4 samples only: for each
  input whose last sample is older than 0.2 s (setpoint) or 1 s (status, land
  detector), in vehicle time, it takes a new one, waiting at most 2 s in
  total, and never judges a sample left over from an earlier decision. With
  PX4 silent it is refused after the wait, naming the stale input.
- **An accepted OPEN the board has not confirmed is withdrawn** (back to
  CLOSE) as soon as the gate stops holding, and reported when the board does
  not report open within 2.5 s.
- **The operator's override** (`GripperCommand.operator_override`, for an
  operator's explicit Open or Close only) skips the gate with a WARN naming
  what it overrode; an overridden OPEN stays commanded until a CLOSE.
- The node never commands OPEN on its own initiative.
- **No stray byte or parameter frame can open or close the gripper.** Open
  and close are two-byte commands (`A5 5A`, `C3 3C`); no single byte is a
  command, and no parameter frame, nor any part of one that lost bytes (its
  start byte, for example), contains either pair (PROTOCOL.md, "Why these
  pairs"). Every serial write (a two-byte command or a whole 7-byte parameter
  frame) goes through one writer as one `write()` call, and parameter frames
  go out in any gripper state.
- **A board of another protocol version is never written to** (the driver
  speaks protocol 2.1 only): gripper commands answer ERROR with the reason. A
  firmware 2.0 board (protocol 2.0, single-byte open and close) is refused
  with "flash firmware 2.1".

The board's closed flag is derived from sensed current (PROTOCOL.md):
consumers must debounce and verify a latch before relying on it.

## Topics and services

All in the node's namespace, `/payload/charger_gripper` by default (node
`/payload/charger_gripper/charger_gripper`):

| Name | Type | QoS |
|------|------|-----|
| `gripper_status` | `GripperStatus` | best effort |
| `charger_status` | `ChargerStatus` | best effort |
| `charger_operating_mode` | `ChargerOperatingMode` | best effort |
| `battery_voltage` | `std_msgs/Float32` (V, averaged) | best effort |
| `charging_power` | `std_msgs/Float32` (W, averaged) | best effort |
| `gripper_commanded` | `GripperCommandState` | reliable, transient local, on change and every 1 s |
| `board_status` | `BoardStatus` (every valid frame: counter, sensed current, P&O phase, defaults in effect, ...) | best effort |
| `link_status` | `BoardLinkStatus` (link state, frame and error counters, board parameters desired and in force) | reliable, transient local, on change and every 1 s |
| `/diagnostics` | `diagnostic_msgs/DiagnosticArray` (the link status as one `DiagnosticStatus`) | every 1 s |
| `gripper_command` | `GripperCommand` (service) | |
| `bench_open` | `GripperBenchOpen` (service) | |

## Parameters

The board parameters have absolute names under `/payload/charger_gripper/`, so
an integrator's parameter server can manage them by name. All are read when
the node configures.

| Parameter | Default | Meaning |
|-----------|---------|---------|
| `status_feedback` | `true` | the board sends status frames; `false` only for a gripper wired without feedback (the commanded state stands in for the board's) |
| `command_interface` | `serial` | `serial` or `gpio` (a Raspberry Pi pin through the pigpio daemon) |
| `gripper_open_command`, `gripper_close_command` | `0`, `1` | GPIO interface only: the pin level for open and close (0 low, else high); the serial interface always writes the protocol's two-byte commands |
| `serial_port` | `/dev/ttyACM0` | serial device (a udev symlink is recommended) |
| `serial_baudrate` | `115200` | |
| `serial_timeout` | `0.1` | seconds, at least 0.01 |
| `gripper_command_serial_period_ms` | `500` | resend period of the commanded state |
| `gpio_pin` | `17` | GPIO pin |
| `status_timer_period_ms` | `100` | serial read period |
| `battery_voltage_average_frames`, `charging_power_average_frames` | `5`, `3` | moving-average windows (frames) |
| `board_threshold_high_mode3_mode1` | `2120` | board parameter 1, 1948-4095, at least the low threshold; **runtime-editable** |
| `board_threshold_low_mode3_mode1` | `2000` | board parameter 2, 0-2148, at most the high threshold; **runtime-editable** |
| `board_charger_power_threshold` | `50` | board parameter 3 (W x 10), 10-1000; **runtime-editable** |

The three board parameters are written to the board at start and on every
change (PROTOCOL.md, "What the driver does"); a change that is out of range or
would put LOW above HIGH is refused by the node. The others are read when the
node configures.

The link's timers (reading, reconnecting, resending, the periodic state) run
on a steady clock, so with `use_sim_time` the link works before `/clock` is
published. PX4's samples (the OPEN gate's vehicle status, land detector and
thrust setpoint) judge the vehicle: under `use_sim_time` their ages are
measured in simulation time (they count as missing until `/clock` arrives),
so a simulation running slower than real time does not make them stale.

Plus `bench_interlock` (relative name, default `""`), below. Environment:
`CHARGER_GRIPPER_LOG_LEVEL` sets the log level; with `SIMULATION=true`,
`CHARGER_GRIPPER_DEBUG_PORT` starts a debugpy listener.

```bash
ros2 run magnetic_charger_gripper charger_gripper_node.py --ros-args \
  -p /payload/charger_gripper/serial_port:=/dev/ttyACM0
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
`bench_interlock:="my_package.my_module:MyInterlock"`, a subclass of
`magnetic_charger_gripper.bench_interlock.BenchInterlock`
([bench_interlock.py](magnetic_charger_gripper/magnetic_charger_gripper/bench_interlock.py)).
An interlock that cannot be loaded fails the configure transition. Its
optional `expected_latch(now)` names why a latch while armed is expected (a
cable landing in progress): the driver then logs that latch as information
instead of a warning. The latch rule is the same either way.

## Simulated board

`magnetic_charger_gripper_sim sim_charger_gripper_board` (node
`/payload/charger_gripper/sim_board`) is the board, not the driver: it speaks
protocol 2.1 on a pseudo-terminal and symlinks it at `serial_link`
(`/tmp/magnetic_charger_gripper_sim/board`); point the driver's
`serial_port` at that link and run the driver as on the aircraft. The board
starts powered on (frame counter 0, defaults in effect), applies set/get with
the firmware's rules, acks every frame, takes the two-byte open and close
commands (and no single byte), sends
a status frame at `status_publish_rate_hz` (1 Hz) while the Gazebo latch
state is fresh, models charging into PX4's simulated battery
(`/fmu/out/battery_status` in, `/fmu/in/sim_battery_charge` out), and
publishes `/payload/charger_gripper/sim_state` (the raw Gazebo latch state),
`/payload/charger_gripper/px4_battery_source_fresh` and its own `~/state`
(1 Hz, also a liveness heartbeat).

The gripper itself is a Gazebo model (a system plugin of the integrating
stack's aircraft model). The board talks to it over gz-transport
`gz.msgs.StringMsg`:

- **Gazebo latch protocol.** Commands on `gz_command_topic`
  (`/sim/charger_gripper/command`): `armed` (close) and `open`. State on
  `gz_state_topic` (`/sim/charger_gripper/state`), at least every
  `gz_state_timeout_s`: `key=value` pairs separated by `;`, with `armed=0|1`,
  `triggered=0|1`, `latched=0|1` and `conductor=<id>`; other keys are logged.
  A CLOSE command arms the latch when the gripper is open (repeated CLOSEs,
  which the driver resends, change nothing); an OPEN command opens it.

`fault_false_latch` (a parameter of the board node, set at run time, `""` off)
reproduces a board that reports closed while the gripper only touched the
conductor: `flicker:<pattern>` (for example `flicker:1010`) drops the Gazebo
latch at its first latch and reports the pattern, one character per frame,
with the charger disabled, then open; `held` drops the latch but keeps
reporting closed and charging until an OPEN. The next CLOSE after the fault
re-arms the latch and starts a new arm cycle, in which the fault fires again
([false_latch_fault.hpp](magnetic_charger_gripper_sim/include/magnetic_charger_gripper_sim/false_latch_fault.hpp)).

## Building and testing

```bash
colcon build --packages-up-to magnetic_charger_gripper magnetic_charger_gripper_sim
colcon test --packages-select magnetic_charger_gripper_interfaces magnetic_charger_gripper magnetic_charger_gripper_sim
```

Dependencies: ROS 2 Jazzy, `px4_msgs`, `pyserial`, Gazebo
Harmonic's gz-transport and gz-msgs (simulated board only), optionally
`pigpio` (GPIO interface). The node tests take a coordinated ROS domain of
their own (`domain_coordinator`; `test/conftest.py`).
`magnetic_charger_gripper.testing.FakeBoard` emulates the board on a
pseudo-terminal for tests of stacks that integrate the driver.

## License

MIT, see [LICENSE](LICENSE).
