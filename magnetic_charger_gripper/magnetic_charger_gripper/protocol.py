"""The board's serial protocol 2.1 (no ROS): frames, checksums, the stream
parser and the link's health.

See PROTOCOL.md at the repository root. In short (115200 8N1):

- board -> driver, about 1 Hz: a 15-byte status frame
  ``FA 21 cnt Vbat(2) P(2) charger mode gripper I(2) flags xor FC``;
- board -> driver: an 8-byte ack for every command frame
  ``F8 op id value(2) status xor FC``, and unsolicited "malformed" acks;
- driver -> board: the two-byte commands ``A5 5A`` (open) and ``C3 3C``
  (close), and 7-byte parameter command frames ``FB op id value(2) xor FD``.
  No single byte is a command, and no frame, part of a frame or frame with
  lost bytes forms one.

There is no backwards compatibility: a board that sends another protocol
version (protocol 2.0 boards send version 0x02 and take single-byte
commands; a v1 board sends 9-byte frames) is reported, never driven.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import List, Optional, Tuple, Union

# Status frame byte 1: major version in the high nibble, minor in the low one.
PROTOCOL_VERSION = 0x21
PROTOCOL_VERSION_2_0 = 0x02  # firmware 2.0.x: single-byte open and close


def protocol_version_name(version: int) -> str:
    """``0x21`` -> ``"2.1"``."""
    return f"{version >> 4}.{version & 0x0F}" if version >= 0x10 else f"{version}.0"


STATUS_START = 0xFA
STATUS_END = 0xFC
STATUS_FRAME_LEN = 15
V1_STATUS_FRAME_LEN = 9

ACK_START = 0xF8
ACK_END = 0xFC
ACK_FRAME_LEN = 8

CMD_START = 0xFB
CMD_END = 0xFD
CMD_FRAME_LEN = 7

OP_SET = 1
OP_GET = 2

ACK_OK = 0
ACK_OUT_OF_RANGE = 1
ACK_BAD_CHECKSUM = 2
ACK_UNKNOWN = 3
ACK_MALFORMED = 4
ACK_STATUS_NAMES = {
    ACK_OK: "ok",
    ACK_OUT_OF_RANGE: "out of range",
    ACK_BAD_CHECKSUM: "bad checksum",
    ACK_UNKNOWN: "unknown id or op",
    ACK_MALFORMED: "malformed",
}

FLAG_PO_HIGH = 0x01
FLAG_DEFAULTS_IN_EFFECT = 0x02

# The two-byte commands, each written with one write() call. A first byte
# (>= 0x80) followed by its complement: no command frame with op, id and
# value high byte below 0x80 (every frame with a value 0..32767) holds such a
# pair, even with any of its bytes lost (PROTOCOL.md, "Why these pairs").
OPEN_COMMAND = bytes([0xA5, 0x5A])
CLOSE_COMMAND = bytes([0xC3, 0x3C])
# The command frames' values must stay in this range for that guarantee.
COMMAND_VALUE_MIN = 0
COMMAND_VALUE_MAX = 0x7FFF

# A partial frame not completed within this time is dropped as truncated. The
# driver reads the port every 100 ms by default, so a frame split over two
# reads is normal.
TRUNCATED_FRAME_TIMEOUT_S = 0.5
# Frame counter gaps are not counted across a silence this long: the 8-bit
# counter wraps every 256 frames (about 4 minutes at 1 Hz).
COUNTER_GAP_MAX_SILENCE_S = 60.0


@dataclass(frozen=True)
class ParameterSpec:
    id: int
    name: str
    default: int
    minimum: int
    maximum: int
    unit: str


THRESHOLD_HIGH = ParameterSpec(1, "THRESHOLD_HIGH_MODE3_MODE1", 2120, 1948, 4095, "raw ADC")
THRESHOLD_LOW = ParameterSpec(2, "THRESHOLD_LOW_MODE3_MODE1", 2000, 0, 2148, "raw ADC")
CHARGER_POWER_THRES = ParameterSpec(3, "CHARGER_POWER_THRES", 50, 10, 1000, "W x 10")
PARAMETERS = {spec.id: spec for spec in (THRESHOLD_HIGH, THRESHOLD_LOW, CHARGER_POWER_THRES)}


def parameter_problem(values: dict) -> Optional[str]:
    """Why a full set of board parameter values {id: value} is invalid, or
    None: each in its range, and LOW <= HIGH."""
    for spec in PARAMETERS.values():
        value = values.get(spec.id)
        if value is None:
            return f"{spec.name} is missing"
        if not spec.minimum <= int(value) <= spec.maximum:
            return f"{spec.name} {value} is outside {spec.minimum}..{spec.maximum}"
    if values[THRESHOLD_LOW.id] > values[THRESHOLD_HIGH.id]:
        return (f"{THRESHOLD_LOW.name} {values[THRESHOLD_LOW.id]} is above "
                f"{THRESHOLD_HIGH.name} {values[THRESHOLD_HIGH.id]}")
    return None


def xor_checksum(data: bytes) -> int:
    checksum = 0
    for byte in data:
        checksum ^= byte
    return checksum


def _int16(high: int, low: int) -> int:
    value = (high << 8) | low
    return value - 0x10000 if value & 0x8000 else value


@dataclass(frozen=True)
class StatusFrame:
    """A valid protocol 2.1 status frame. battery_voltage_x100 is V x 100,
    charging_power_x10 the instantaneous charging power in W x 10,
    sensed_current_raw the raw 12-bit ADC value the board's closed decision
    compares (mid-scale, about 2048, is zero current)."""

    counter: int
    battery_voltage_x100: int
    charging_power_x10: int
    charger_status: int
    operating_mode: int
    gripper_status: int
    sensed_current_raw: int
    flags: int

    @property
    def po_phase_high(self) -> bool:
        return bool(self.flags & FLAG_PO_HIGH)

    @property
    def defaults_in_effect(self) -> bool:
        return bool(self.flags & FLAG_DEFAULTS_IN_EFFECT)


@dataclass(frozen=True)
class Ack:
    op: int
    id: int
    value: int
    status: int

    @property
    def status_name(self) -> str:
        return ACK_STATUS_NAMES.get(self.status, f"status {self.status}")


def encode_status(frame: StatusFrame, *, version: int = PROTOCOL_VERSION) -> bytes:
    body = bytes([
        version & 0xFF,
        frame.counter & 0xFF,
        (frame.battery_voltage_x100 >> 8) & 0xFF, frame.battery_voltage_x100 & 0xFF,
        (frame.charging_power_x10 >> 8) & 0xFF, frame.charging_power_x10 & 0xFF,
        frame.charger_status & 0xFF,
        frame.operating_mode & 0xFF,
        frame.gripper_status & 0xFF,
        (frame.sensed_current_raw >> 8) & 0xFF, frame.sensed_current_raw & 0xFF,
        frame.flags & 0xFF,
    ])
    return bytes([STATUS_START]) + body + bytes([xor_checksum(body), STATUS_END])


def encode_ack(op: int, parameter_id: int, value: int, status: int) -> bytes:
    raw = value & 0xFFFF
    body = bytes([op & 0xFF, parameter_id & 0xFF, raw >> 8, raw & 0xFF, status & 0xFF])
    return bytes([ACK_START]) + body + bytes([xor_checksum(body), ACK_END])


def encode_command(op: int, parameter_id: int, value: int = 0) -> bytes:
    """A 7-byte parameter command frame (written with one write() call).
    Only values 0..32767: a negative value's high byte could be the first
    byte of a command pair."""
    if not COMMAND_VALUE_MIN <= value <= COMMAND_VALUE_MAX:
        raise ValueError(f"value {value} is outside {COMMAND_VALUE_MIN}..{COMMAND_VALUE_MAX}")
    raw = value & 0xFFFF
    body = bytes([op & 0xFF, parameter_id & 0xFF, raw >> 8, raw & 0xFF])
    return bytes([CMD_START]) + body + bytes([xor_checksum(body), CMD_END])


def decode_status(frame: bytes) -> StatusFrame:
    return StatusFrame(
        counter=frame[2],
        battery_voltage_x100=(frame[3] << 8) | frame[4],
        charging_power_x10=(frame[5] << 8) | frame[6],
        charger_status=frame[7],
        operating_mode=frame[8],
        gripper_status=frame[9],
        sensed_current_raw=(frame[10] << 8) | frame[11],
        flags=frame[12],
    )


def decode_ack(frame: bytes) -> Ack:
    return Ack(op=frame[1], id=frame[2], value=_int16(frame[3], frame[4]), status=frame[5])


def _valid_status(buf: bytes) -> bool:
    return (len(buf) >= STATUS_FRAME_LEN and buf[0] == STATUS_START and buf[1] == PROTOCOL_VERSION
            and buf[14] == STATUS_END and xor_checksum(buf[1:13]) == buf[13])


def _valid_ack(buf: bytes) -> bool:
    return (len(buf) >= ACK_FRAME_LEN and buf[0] == ACK_START and buf[7] == ACK_END
            and xor_checksum(buf[1:6]) == buf[6])


@dataclass
class LinkStats:
    """Counters of the link since the parser was created."""

    status_frames: int = 0
    acks: int = 0
    bad_checksum: int = 0
    bad_end: int = 0
    truncated: int = 0
    wrong_version: int = 0
    v1_frames: int = 0
    skipped_bytes: int = 0
    lost_frames: int = 0
    board_restarts: int = 0
    # The version byte of the last framed frame of another version (a
    # protocol 2.0 board sends 0x02), None when none was seen.
    other_version: Optional[int] = None


Event = Union[StatusFrame, Ack]


@dataclass
class StreamParser:
    """Frames the board's byte stream into status frames and acks.

    Frames are length-based (their data may hold any byte, the start bytes
    included). A frame with a wrong end byte, checksum or version is dropped
    and counted, and the parser resynchronises on the next start byte; while
    it resynchronises, further invalid candidates count as skipped bytes, not
    as more bad frames. A frame cut short (the next frame starts inside it)
    counts as truncated, as does a partial frame that does not complete
    within TRUNCATED_FRAME_TIMEOUT_S. A v1 board's 9-byte frames count as v1
    frames (``version_mismatch``).
    """

    stats: LinkStats = field(default_factory=LinkStats)
    _buf: bytearray = field(default_factory=bytearray)
    _last_byte_time: Optional[float] = None
    _resyncing: bool = False
    _last_counter: Optional[int] = None
    _last_status_time: Optional[float] = None
    last_status_time: Optional[float] = None
    last_v1_time: Optional[float] = None

    def reset(self) -> None:
        """A new link (the port was reopened): drop partial data and forget the
        counter (the gap across a reconnect is unknown)."""
        self._buf.clear()
        self._last_byte_time = None
        self._resyncing = False
        self._last_counter = None
        self._last_status_time = None

    def feed(self, data: bytes, now: float) -> Tuple[List[Event], List[str]]:
        """Bytes received at ``now`` (monotonic seconds). Returns the valid
        events in order and notes on the link (a board restart, lost frames)."""
        notes: List[str] = []
        if self._buf and self._last_byte_time is not None and data \
                and now - self._last_byte_time > TRUNCATED_FRAME_TIMEOUT_S:
            self._drop_stale_partial()
        if data:
            self._buf.extend(data)
            self._last_byte_time = now
        events: List[Event] = []
        while self._buf:
            start = self._buf[0]
            if start not in (STATUS_START, ACK_START):
                skip = 0
                while skip < len(self._buf) and self._buf[skip] not in (STATUS_START, ACK_START):
                    skip += 1
                del self._buf[:skip]
                self.stats.skipped_bytes += skip
                continue
            length = STATUS_FRAME_LEN if start == STATUS_START else ACK_FRAME_LEN
            if start == STATUS_START and len(self._buf) >= 2 and self._buf[1] != PROTOCOL_VERSION:
                if self._try_other_version(now):
                    continue
            if len(self._buf) < length:
                if self._cut_short(len(self._buf)):
                    continue
                break
            candidate = bytes(self._buf[:length])
            if start == STATUS_START and _valid_status(candidate):
                del self._buf[:length]
                self._resyncing = False
                frame = decode_status(candidate)
                notes.extend(self._track_counter(frame, now))
                self.stats.status_frames += 1
                self.last_status_time = now
                events.append(frame)
                continue
            if start == ACK_START and _valid_ack(candidate):
                del self._buf[:length]
                self._resyncing = False
                self.stats.acks += 1
                events.append(decode_ack(candidate))
                continue
            if self._cut_short(length):
                continue
            if not self._resyncing:
                end_ok = candidate[length - 1] == (STATUS_END if start == STATUS_START else ACK_END)
                if end_ok:
                    self.stats.bad_checksum += 1
                else:
                    self.stats.bad_end += 1
                self._resyncing = True
            else:
                self.stats.skipped_bytes += 1
            del self._buf[:1]
        return events, notes

    def flush_stale(self, now: float) -> None:
        """Drop a partial frame that has waited too long (call when idle)."""
        if self._buf and self._last_byte_time is not None and now - self._last_byte_time > TRUNCATED_FRAME_TIMEOUT_S:
            self._drop_stale_partial()

    @property
    def version_mismatch(self) -> bool:
        """The board sends frames of another protocol version and no valid
        2.1 frame since (or ever)."""
        return self.last_v1_time is not None and (
            self.last_status_time is None or self.last_v1_time > self.last_status_time)

    # ------------------------------------------------------------ helpers
    def _drop_stale_partial(self) -> None:
        if self._buf and self._buf[0] in (STATUS_START, ACK_START) and not self._resyncing:
            self.stats.truncated += 1
            self._resyncing = True
        else:
            self.stats.skipped_bytes += 1
        del self._buf[:1]
        # Whatever follows is rescanned on the next feed.

    def _cut_short(self, upto: int) -> bool:
        """A start byte inside the first ``upto`` buffered bytes begins a valid
        frame: the frame before it was cut short (truncated)."""
        for index in range(1, upto):
            byte = self._buf[index]
            if byte == STATUS_START and _valid_status(bytes(self._buf[index:index + STATUS_FRAME_LEN])) \
                    or byte == ACK_START and _valid_ack(bytes(self._buf[index:index + ACK_FRAME_LEN])):
                if not self._resyncing:
                    self.stats.truncated += 1
                else:
                    self.stats.skipped_bytes += index
                del self._buf[:index]
                self._resyncing = False
                return True
        return False

    def _try_other_version(self, now: float) -> bool:
        """A 0xFA whose version byte is not 0x21: a v1 frame (9 bytes, 0xFC
        last) or a framed frame of another version (0x02: protocol 2.0).
        Returns True when consumed."""
        if len(self._buf) >= V1_STATUS_FRAME_LEN and self._buf[V1_STATUS_FRAME_LEN - 1] == STATUS_END:
            del self._buf[:V1_STATUS_FRAME_LEN]
            self.stats.v1_frames += 1
            self.last_v1_time = now
            self._resyncing = False
            return True
        if len(self._buf) >= STATUS_FRAME_LEN and self._buf[STATUS_FRAME_LEN - 1] == STATUS_END \
                and xor_checksum(bytes(self._buf[1:13])) == self._buf[13]:
            self.stats.other_version = self._buf[1]
            del self._buf[:STATUS_FRAME_LEN]
            self.stats.wrong_version += 1
            self.last_v1_time = now
            self._resyncing = False
            return True
        return False

    def _track_counter(self, frame: StatusFrame, now: float) -> List[str]:
        notes: List[str] = []
        last, last_time = self._last_counter, self._last_status_time
        self._last_counter, self._last_status_time = frame.counter, now
        if last is None or last_time is None or now - last_time > COUNTER_GAP_MAX_SILENCE_S:
            return notes
        expected = (last + 1) & 0xFF
        if frame.counter == expected:
            return notes
        if frame.counter == 0:
            self.stats.board_restarts += 1
            notes.append(f"board restart (frame counter {last} -> 0)")
            return notes
        gap = (frame.counter - expected) & 0xFF
        self.stats.lost_frames += gap
        notes.append(f"{gap} status frame(s) lost (counter {last} -> {frame.counter})")
        return notes


class MovingAverage:
    """The mean of the last ``size`` samples (the driver's filter: the board
    sends instantaneous values)."""

    def __init__(self, size: int) -> None:
        self.size = int(size)
        self._samples: List[float] = []

    def add(self, sample: float) -> float:
        self._samples.append(sample)
        if len(self._samples) > self.size:
            self._samples.pop(0)
        return sum(self._samples) / len(self._samples)
