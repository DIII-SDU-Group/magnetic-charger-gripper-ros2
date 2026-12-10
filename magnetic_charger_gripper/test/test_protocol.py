"""The board's serial protocol: framing, parsing and the driver's averages."""

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from magnetic_charger_gripper.protocol import (  # noqa: E402
    DEFAULT_FIRST_BYTE,
    DEFAULT_FRAME_LENGTH,
    DEFAULT_LAST_BYTE,
    FrameLayout,
    MovingAverage,
    parse_status_frame,
    take_status_frames,
)
from magnetic_charger_gripper.testing import FakeBoard  # noqa: E402

FIRST, LAST, LENGTH = 0xAA, 0x55, 6


def frame(payload: bytes) -> bytes:
    assert len(payload) == LENGTH - 2
    return bytes([FIRST]) + payload + bytes([LAST])


def take(pending: bytearray, data: bytes):
    return take_status_frames(pending, data, FIRST, LAST, LENGTH)


def test_every_frame_waiting_in_one_read_is_taken():
    # One byte per 10 ms tick capped the node at ~11 frames/s.
    pending = bytearray()
    frames, dropped = take(pending, frame(b"\x01\x02\x03\x04") + frame(b"\x05\x06\x07\x08"))
    assert frames == [frame(b"\x01\x02\x03\x04"), frame(b"\x05\x06\x07\x08")]
    assert dropped == 0 and not pending


def test_a_frame_split_across_reads_completes_on_the_next_read():
    pending = bytearray()
    data = frame(b"\x01\x02\x03\x04")
    assert take(pending, data[:3]) == ([], 0)
    assert take(pending, data[3:]) == ([data], 0)


def test_bytes_before_a_first_byte_are_skipped():
    pending = bytearray()
    assert take(pending, b"\x00\x11" + frame(b"\x01\x02\x03\x04")) == ([frame(b"\x01\x02\x03\x04")], 0)


def test_a_wrong_last_byte_drops_the_frame_and_the_stream_resynchronises():
    pending = bytearray()
    bad = bytes([FIRST]) + b"\x01\x02\x03\x04" + b"\x00"
    frames, dropped = take(pending, bad + frame(b"\x05\x06\x07\x08"))
    assert frames == [frame(b"\x05\x06\x07\x08")]
    assert dropped == 1


def test_the_default_layout_parses_a_board_frame():
    # PROTOCOL.md: FA | Vbat (BE, V x 100) | power (BE, W x 10) | charger status
    # | operating mode | gripper | FC.
    data = bytes([0xFA, 0x09, 0x6A, 0x01, 0xC2, 0x01, 0x02, 0x01, 0xFC])
    frames, dropped = take_status_frames(bytearray(), data, DEFAULT_FIRST_BYTE, DEFAULT_LAST_BYTE,
                                         DEFAULT_FRAME_LENGTH)
    assert dropped == 0 and frames == [data]
    fields = parse_status_frame(frames[0], FrameLayout())
    assert fields.battery_voltage_raw == 0x096A  # 24.10 V
    assert fields.charging_power_raw == 0x01C2  # 45.0 W
    assert (fields.charger_status, fields.charger_operating_mode, fields.gripper_status) == (1, 2, 1)


def test_the_fake_board_sends_the_default_layout():
    board = FakeBoard()
    try:
        board.charging_power_raw = 450
        board.charger_status, board.operating_mode = 1, 2
        data = board.frame(1)
        assert len(data) == DEFAULT_FRAME_LENGTH
        fields = parse_status_frame(data, FrameLayout())
        assert (fields.charging_power_raw, fields.charger_status, fields.charger_operating_mode,
                fields.gripper_status) == (450, 1, 2, 1)
    finally:
        board.close()


def test_the_moving_average_keeps_the_last_samples():
    average = MovingAverage(3)
    assert [average.add(value) for value in (3.0, 6.0, 9.0, 12.0)] == [3.0, 4.5, 6.0, 9.0]
