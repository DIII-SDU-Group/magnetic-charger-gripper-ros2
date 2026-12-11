# Board serial protocol (2.1)

The magnetic charger/gripper board talks to the companion computer over a USB
serial port at **115200 baud, 8N1**. This driver speaks **protocol 2.1**
(board firmware 2.1) only: the firmware is versioned, and a board of another
version is reported and never written to. That includes a firmware 2.0 board
(protocol 2.0), whose single-byte open and close commands a parameter frame
that lost its start byte could trigger, and a v1 board (9-byte status
frames).

## Status frame (board to driver, 15 bytes)

About once per second.

| Byte | Field | Encoding |
|-----:|-------|----------|
| 0 | start | `0xFA` |
| 1 | protocol version | `0x21` (2.1: major version in the high nibble, minor in the low nibble; firmware 2.0 sends `0x02`) |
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

Example: `FA 21 2A 09 29 01 38 01 02 01 08 48 03 53 FC` is frame 42, 23.45 V,
31.2 W, charging, mode 2, closed, 2120, P&O high and defaults in effect.

## Commands (driver to board)

**Open and close are two-byte commands**, written back to back with one
`write()`, outside a command frame:

| Bytes | Command | Accepted |
|-------|---------|----------|
| `A5 5A` | open the core | in any mode |
| `C3 3C` | close (arm) it | only in the open-core modes 5-8 |

The board takes the second byte only within 100 ms of the first; a first
byte followed by anything else is dropped, and that next byte is read on its
own (it may start a frame or another pair). **No single byte is a command**:
every byte outside a pair or a frame is ignored (protocol 2.0's `0x00`, `'o'`
and `0x01` too).

**Why these pairs.** In protocol 2.0, open (`0x00`) and close (`0x01`) were
single bytes on the same line as the parameter frames, so a frame that lost
its `0xFB` start byte had its data bytes read as commands, and a `0x00` (the
value bytes of a get, the high byte of a small value) opened the core. The
pairs are chosen so that nothing derived from parameter frames can form one:

- The first bytes, `A5` and `C3`, are `0x80` or above. In a frame
  `FB op id vH vL ck FD` with a value 0-32767 (every frame the driver sends:
  all parameter ranges lie in 0-4095, and a get sends 0), op, id and the value
  high byte vH are below `0x80`, so a first byte can only be the value low
  byte vL or the checksum ck.
- Each second byte is the complement of its first (`A5 XOR FF = 5A`,
  `C3 XOR FF = 3C`), so the two differ in bit 7. The checksum is
  `vL XOR (op XOR id XOR vH)` with `op XOR id XOR vH` below `0x80`: it has the
  same bit 7 as vL and can never complete a pair that starts at vL. After ck
  comes `FD`, which is no second byte.
- So no two bytes of one frame, in order, form a command, which is what
  losing any of its bytes (the start byte, others, or the end of the frame)
  can bring together. Bytes inside a frame whose start byte arrived are data
  anyway. Across a frame boundary, a command needs five bytes in a row lost
  (the end byte, then the next frame's `FB`, op, id and vH).
- Open and close differ in 8 of their 16 bits; no byte of either is `00` or
  `FF` (a break, an idle line) or a frame marker (`F8`, `FA`-`FD`); a command
  that loses its first byte leaves a lone second byte, which is ignored, and
  one command cannot turn into the other by losing a byte.

The driver therefore writes only values 0-32767 (`encode_command` refuses
others).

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
for 100 ms, is dropped as malformed; a wrong seventh byte is then read as if
outside a frame (the frame lost a byte, so it was sent next: a command that
directly follows such a frame is not lost). A stray `0xFB` makes the board
take the next six bytes as a frame: a command among them is lost, never
changed into another (the driver resends its commanded state).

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
- **Version.** Status frames of another version put the link in
  `LINK_VERSION_MISMATCH`: the driver writes nothing (gripper commands answer
  ERROR with the reason) until valid 2.1 frames arrive. The reason names a
  firmware 2.0 board (version `0x02`: "flash firmware 2.1"), a v1 board
  (9-byte frames) or the version byte seen. With `status_feedback` false the
  board sends nothing to check: it must run firmware 2.1.
- **Parameters.** The driver sets all three parameters when it starts, after
  a board restart, whenever a status frame shows "defaults in effect", and on
  every change of its parameters. Each frame waits for its ack (0.4 s, three
  attempts, 0.15 s apart); the two thresholds are written in an order that
  keeps LOW <= HIGH at every step (the values in force are read first when
  unknown). A failed write keeps the link running, reads back the values in
  force, reports a degraded state and retries with a backoff (2 s doubling to
  60 s). Gripper commands never wait for it.
- **One writer.** Every write (a two-byte command or a whole 7-byte frame)
  goes through one writer as one `write()` call, never interleaved. Parameter
  frames are written in any gripper state (no frame can open or close the
  gripper, above), once the link is up with a fresh status frame; until then
  they wait (`PARAMETERS_DEFERRED`).
- **Averages.** The battery voltage and charging power topics are moving
  averages over `battery_voltage_average_frames` and
  `charging_power_average_frames` frames; the board sends instantaneous
  values (`board_status` has each frame's own).
- **Port.** The port is opened with `HUPCL` cleared, so closing it leaves DTR
  asserted and a board with a DTR auto-reset is not reset when it is opened
  again.
