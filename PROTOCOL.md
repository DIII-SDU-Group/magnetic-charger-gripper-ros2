# Board serial protocol (v2)

The magnetic charger/gripper board talks to the companion computer over a USB
serial port at **115200 baud, 8N1**. This driver speaks **protocol v2** only:
the firmware is versioned, and a board of another version (a v1 board sends
9-byte status frames) is reported and never written to.

## Status frame (board to driver, 15 bytes)

About once per second.

| Byte | Field | Encoding |
|-----:|-------|----------|
| 0 | start | `0xFA` |
| 1 | protocol version | `2` |
| 2 | frame counter | uint8, +1 per frame, wraps 255 -> 0, 0 at power-on |
| 3-4 | battery voltage | uint16, big-endian, V x 100 |
| 5-6 | charging power | uint16, big-endian, W x 10, instantaneous |
| 7 | charger status | `0` disabled, `1` charging, `2` fully charged |
| 8 | operating mode | see below |
| 9 | gripper status | `0` open, `1` closed |
| 10-11 | sensed core current | uint16, big-endian, raw 12-bit ADC units |
| 12 | flags | bit 0: P&O phase high; bit 1: defaults in effect (no parameter set since power-on); bits 2-7: 0 |
| 13 | checksum | XOR of bytes 1-12 |
| 14 | end | `0xFC` |

Operating modes: `1` mode 1, `2` mode 2 (charging), `3` mode 3 (harvesting,
not charging), `4` mode 2 to mode 3, `5`-`7` open-core entered from mode 1-3,
`8` open-core done.

**Sensed core current.** The value the board's closed decision compares, in
raw ADC units: mid-scale (about 2048) is zero current. It is 0 in the modes
in which the board does not sense it (mode 2 and the open-core modes).

**The gripper status is inferred** from the sensed current (or, in mode 2,
from the charging power); there is no mechanical latch sensor. A closed flag
can appear, and flicker, before or without the gripper retaining a
conductor: consumers must debounce it and verify the latch by other means.

Example: `FA 02 2A 09 29 01 38 01 02 01 08 48 03 70 FC` is frame 42, 23.45 V,
31.2 W, charging, mode 2, closed, 2120, P&O high and defaults in effect.

## Commands (driver to board)

**Single bytes** (as in v1): `0x00` (or `'o'`) opens the core in any mode;
`0x01` closes (arms) it, accepted only in the open-core modes 5-8. Every other
byte outside a command frame is ignored.

**Parameter command frame** (7 bytes):

| Byte | Field | Encoding |
|-----:|-------|----------|
| 0 | start | `0xFB` |
| 1 | op | `1` set, `2` get |
| 2 | id | parameter id |
| 3-4 | value | int16, big-endian (ignored for get) |
| 5 | checksum | XOR of bytes 1-4 |
| 6 | end | `0xFD` |

Example: set id 1 to 2200 is `FB 01 01 08 98 90 FD`. Bytes 1-5 are data and
may take any value. A frame whose seventh byte is not `0xFD`, or that stops
for 100 ms, is dropped as malformed.

**Ack frame** (board to driver, 8 bytes), exactly one per command frame:

| Byte | Field | Encoding |
|-----:|-------|----------|
| 0 | start | `0xF8` |
| 1 | op | echoed (0 if not received) |
| 2 | id | echoed (0 if not received) |
| 3-4 | value | int16, big-endian: the value now in force for that id |
| 5 | status | `0` ok, `1` out of range (also a set that would make LOW > HIGH), `2` bad checksum, `3` unknown id or op, `4` malformed |
| 6 | checksum | XOR of bytes 1-5 |
| 7 | end | `0xFC` |

Example: get id 1 answered with 2120 is `F8 02 01 08 48 00 43 FC`. The
malformed ack of a partial frame is unsolicited: it arrives about 100 ms after
the partial frame. Acks may arrive between status frames at any time.

## Runtime parameters

RAM only: at every power-on the defaults are back, flag bit 1 is set and the
frame counter restarts at 0.

| Id | Name | Default | Range | Unit |
|---:|------|--------:|-------|------|
| 1 | `THRESHOLD_HIGH_MODE3_MODE1` | 2120 | 1948-4095 | raw ADC, compared in the high P&O phase |
| 2 | `THRESHOLD_LOW_MODE3_MODE1` | 2000 | 0-2148 | raw ADC, compared in the low P&O phase |
| 3 | `CHARGER_POWER_THRES` | 50 | 10-1000 | W x 10: in mode 2, charging and closed at or above it |

After every set, `THRESHOLD_LOW <= THRESHOLD_HIGH` must hold (equal is
allowed); a set that would break it is refused (status 1). A threshold on the
wrong side of the zero-current level makes the board report closed without
line current: check the sensed current with no conductor before tuning.

## What the driver does

- **Framing.** Frames are length-based; data bytes may equal any start or end
  byte. A frame with a wrong checksum, end byte or version is dropped and
  counted once, and the parser resynchronises on the next start byte. A frame
  cut short by the next one, or not completed within 0.5 s, is counted as
  truncated. Gaps in the frame counter are counted as lost frames; a counter
  restart at 0 is a board restart.
- **Version.** 9-byte v1 frames, or framed frames of another version, put the
  link in `LINK_VERSION_MISMATCH`: the driver writes nothing (gripper commands
  answer ERROR with the reason) until valid v2 frames arrive.
- **Parameters.** The driver sets all three parameters when it starts, after
  a board restart, whenever a status frame shows "defaults in effect", and on
  every change of its parameters. Each frame waits for its ack (0.4 s, three
  attempts, 0.15 s apart); the two thresholds are written in an order that
  keeps LOW <= HIGH at every step (the values in force are read first when
  unknown). A failed write keeps the link running, reads back the values in
  force, reports a degraded state and retries with a backoff (2 s doubling to
  60 s). Gripper commands never wait for it.
- **One writer.** Every write (a command byte or a whole 7-byte frame) goes
  through one writer as one `write()` call, never interleaved. If a frame's
  `0xFB` were lost, its data bytes would be read as single-byte commands (a
  `0x00` is OPEN), so parameter frames are written only while the board
  reports the gripper OPEN (fresh) and the link is up; otherwise they wait
  (`PARAMETERS_DEFERRED`).
- **Averages.** The battery voltage and charging power topics are moving
  averages over `battery_voltage_average_frames` and
  `charging_power_average_frames` frames; the board sends instantaneous
  values (`board_status` has each frame's own).
- **Port.** The port is opened with `HUPCL` cleared, so closing it leaves DTR
  asserted and a board with a DTR auto-reset is not reset when it is opened
  again.
