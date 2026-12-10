# Board serial protocol

The magnetic charger/gripper board talks to the companion computer over a USB
serial port at **115200 baud, 8N1**.

## Status frame (board to driver)

About once per second the board sends a status frame of **9 bytes**. There is
no checksum; the first and last byte delimit the frame.

| Byte | Field | Encoding |
|-----:|-------|----------|
| 0 | start | `0xFA` |
| 1-2 | battery voltage | uint16, big-endian, volts x 100 |
| 3-4 | charging power | uint16, big-endian, watts x 10, instantaneous |
| 5 | charger status | `0` disabled, `1` charging, `2` fully charged |
| 6 | operating mode | see below |
| 7 | gripper status | `0` open, `1` closed |
| 8 | end | `0xFC` |

Operating modes:

| Value | Mode |
|------:|------|
| 1 | mode 1 |
| 2 | mode 2 (charging) |
| 3 | mode 3 (harvesting, not charging) |
| 4 | transition from mode 2 to mode 3 |
| 5-7 | open-core, entered from mode 1-3 |
| 8 | open-core done |

**The gripper status is inferred.** The board derives "closed" from the current
it senses; there is no mechanical latch sensor. A closed flag can therefore
appear, and flicker, before (or without) the gripper retaining a conductor.
Consumers must debounce it and verify the latch by other means (for example a
steady charging power, or a hold check that the conductor carries the
aircraft).

The driver frames the stream byte by byte: bytes before a start byte are
skipped, and a frame whose ninth byte is not the end byte is dropped (the
driver counts and logs dropped frames). Every field index, the frame length
and the start and end bytes are driver parameters (README.md), so a board
revision with another layout needs no code change.

The battery voltage and the charging power are published as moving averages
over the last `battery_voltage_avg_filter_size` and
`charging_power_avg_filter_size` frames. The averaging is the driver's; the
board sends instantaneous values.

## Commands (driver to board)

A command is one byte:

| Byte | Command | Accepted |
|------|---------|----------|
| `0x00` (or `'o'`) | open | in any mode |
| `0x01` | close (arm) | in modes 5-8 only |

The driver sends `gripper_open_command` / `gripper_close_command` (default
`0x00` / `0x01`) and repeats the commanded state every
`gripper_command_serial_period_ms` (default 500 ms), but only after a status
frame has arrived since the port was (re)opened.

With the magnetic gripper, close *arms* it: the board keeps reporting open
until a conducting cable enters the gripper; then it reports closed.

## Port handling

The driver opens the port with `HUPCL` cleared, so closing it (a node stop or
crash) leaves DTR asserted and a board with a DTR auto-reset is not reset when
the port is opened again.
