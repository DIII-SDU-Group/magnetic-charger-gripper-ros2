"""The board's serial protocol (no ROS): status framing, parsing and averaging.

See PROTOCOL.md at the repository root. In short: the board sends a status
frame of ``length`` bytes about once per second, starting with ``first_byte``
and ending with ``last_byte`` (no checksum); the driver writes one command
byte (``open_command`` / ``close_command``).
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import List, Tuple

# The default frame layout (PROTOCOL.md).
DEFAULT_FIRST_BYTE = 0xFA
DEFAULT_LAST_BYTE = 0xFC
DEFAULT_FRAME_LENGTH = 9
DEFAULT_OPEN_COMMAND = 0x00
DEFAULT_CLOSE_COMMAND = 0x01


def take_status_frames(pending: bytearray, data: bytes, first_byte: int, last_byte: int,
                       length: int) -> Tuple[List[bytes], int]:
    """Frames the board's status stream.

    pending holds a partial frame (it starts with first_byte) and keeps the next
    one. Returns the frames completed by data and how many were dropped for a
    wrong last byte; bytes before a first byte are skipped.
    """
    frames: List[bytes] = []
    dropped = 0
    for byte in data:
        if not pending:
            if byte == first_byte:
                pending.append(byte)
            continue
        pending.append(byte)
        if len(pending) == length:
            if byte == last_byte:
                frames.append(bytes(pending))
            else:
                dropped += 1
            pending.clear()
    return frames, dropped


@dataclass(frozen=True)
class FrameLayout:
    """Byte indices of the fields in a status frame."""

    battery_voltage_start_index: int = 1
    battery_voltage_length: int = 2
    charging_power_start_index: int = 3
    charging_power_length: int = 2
    charger_status_index: int = 5
    charger_operating_mode_index: int = 6
    gripper_status_index: int = 7


@dataclass(frozen=True)
class StatusFrame:
    """The raw fields of one status frame.

    battery_voltage_raw is the battery voltage in 1/100 V and
    charging_power_raw the instantaneous charging power in 1/10 W, both
    big-endian on the wire.
    """

    battery_voltage_raw: int
    charging_power_raw: int
    charger_status: int
    charger_operating_mode: int
    gripper_status: int


def _big_endian(frame: bytes, start: int, length: int) -> int:
    # The first and the last byte of the field: high and low byte.
    return int(frame[start]) * 256 + int(frame[start + length - 1])


def parse_status_frame(frame: bytes, layout: FrameLayout) -> StatusFrame:
    return StatusFrame(
        battery_voltage_raw=_big_endian(frame, layout.battery_voltage_start_index, layout.battery_voltage_length),
        charging_power_raw=_big_endian(frame, layout.charging_power_start_index, layout.charging_power_length),
        charger_status=int(frame[layout.charger_status_index]),
        charger_operating_mode=int(frame[layout.charger_operating_mode_index]),
        gripper_status=int(frame[layout.gripper_status_index]),
    )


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
