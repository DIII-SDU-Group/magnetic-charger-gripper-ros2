"""The board's serial protocol v2: encoding, the stream parser and the link's
counters (PROTOCOL.md)."""

import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from magnetic_charger_gripper.protocol import (  # noqa: E402
    ACK_OK,
    ACK_MALFORMED,
    OP_GET,
    OP_SET,
    THRESHOLD_HIGH,
    THRESHOLD_LOW,
    CHARGER_POWER_THRES,
    Ack,
    MovingAverage,
    StatusFrame,
    StreamParser,
    TRUNCATED_FRAME_TIMEOUT_S,
    encode_ack,
    encode_command,
    encode_status,
    parameter_problem,
    xor_checksum,
)
from magnetic_charger_gripper.testing import FakeBoard  # noqa: E402

# The protocol's known-good byte vectors (PROTOCOL.md).
STATUS_VECTOR = bytes([0xFA, 0x02, 0x2A, 0x09, 0x29, 0x01, 0x38, 0x01, 0x02, 0x01, 0x08, 0x48, 0x03, 0x70, 0xFC])
ZERO_STATUS_VECTOR = bytes([0xFA, 0x02] + [0] * 11 + [0x02, 0xFC])
GET_ACK_VECTOR = bytes([0xF8, 0x02, 0x01, 0x08, 0x48, 0x00, 0x43, 0xFC])
SET_COMMAND_VECTOR = bytes([0xFB, 0x01, 0x01, 0x08, 0x98, 0x90, 0xFD])


def status(counter=0, gripper=1, flags=0, current=2120):
    return StatusFrame(counter=counter, battery_voltage_x100=2345, charging_power_x10=312, charger_status=1,
                       operating_mode=2, gripper_status=gripper, sensed_current_raw=current, flags=flags)


def test_checksum():
    assert xor_checksum(bytes([0x01, 0x02, 0x04, 0x08])) == 0x0F
    assert xor_checksum(b"") == 0
    assert xor_checksum(bytes([0xFF, 0xFF])) == 0


def test_the_known_vectors_encode_and_decode():
    assert encode_status(status(counter=0x2A, flags=0x03)) == STATUS_VECTOR
    assert encode_status(StatusFrame(0, 0, 0, 0, 0, 0, 0, 0)) == ZERO_STATUS_VECTOR
    assert encode_ack(OP_GET, 1, 2120, ACK_OK) == GET_ACK_VECTOR
    assert encode_command(OP_SET, 1, 2200) == SET_COMMAND_VECTOR
    events, notes = StreamParser().feed(STATUS_VECTOR + GET_ACK_VECTOR, 0.0)
    assert events == [status(counter=0x2A, flags=0x03), Ack(OP_GET, 1, 2120, ACK_OK)]
    assert events[0].po_phase_high and events[0].defaults_in_effect
    assert notes == []


def test_negative_int16_values_round_trip():
    ack = encode_ack(OP_SET, 2, -1, 1)
    events, _ = StreamParser().feed(ack, 0.0)
    assert events == [Ack(OP_SET, 2, -1, 1)]
    with pytest.raises(ValueError):
        encode_command(OP_SET, 1, 40000)


def test_frames_split_across_reads_and_data_holding_start_bytes():
    parser = StreamParser()
    frame = encode_status(status(counter=0xFA, current=0xFAFC))  # start/end bytes inside the data
    assert parser.feed(frame[:4], 0.0) == ([], [])
    events, _ = parser.feed(frame[4:], 0.05)
    assert events == [status(counter=0xFA, current=0xFAFC)]
    assert parser.stats.status_frames == 1 and parser.stats.skipped_bytes == 0


def test_bytes_before_a_start_byte_are_skipped():
    parser = StreamParser()
    events, _ = parser.feed(b"\x00\x11\x22" + STATUS_VECTOR, 0.0)
    assert events == [status(counter=0x2A, flags=0x03)]
    assert parser.stats.skipped_bytes == 3


@pytest.mark.parametrize("index, counter", [(13, "bad_checksum"), (5, "bad_checksum"), (14, "bad_end")])
def test_a_corrupted_frame_is_dropped_counted_once_and_the_stream_resynchronises(index, counter):
    parser = StreamParser()
    bad = bytearray(encode_status(status(counter=1)))
    bad[index] ^= 0x40
    events, _ = parser.feed(bytes(bad) + encode_status(status(counter=2)), 0.0)
    assert events == [status(counter=2)]
    assert getattr(parser.stats, counter) == 1
    assert parser.stats.bad_checksum + parser.stats.bad_end == 1


def test_a_frame_cut_short_by_the_next_frame_is_truncated():
    parser = StreamParser()
    events, _ = parser.feed(encode_status(status(counter=1))[:9] + encode_status(status(counter=2)), 0.0)
    assert events == [status(counter=2)]
    assert parser.stats.truncated == 1 and parser.stats.bad_checksum == 0 and parser.stats.bad_end == 0


def test_a_partial_frame_that_never_completes_is_truncated():
    parser = StreamParser()
    parser.feed(encode_status(status(counter=1))[:10], 0.0)
    parser.flush_stale(TRUNCATED_FRAME_TIMEOUT_S + 0.1)
    assert parser.stats.truncated == 1
    events, _ = parser.feed(encode_status(status(counter=2)), TRUNCATED_FRAME_TIMEOUT_S + 0.2)
    assert events == [status(counter=2)]


def test_counter_gaps_count_lost_frames_and_a_restart_is_reported():
    parser = StreamParser()
    for counter, t in ((10, 0.0), (11, 1.0), (14, 4.0)):
        events, notes = parser.feed(encode_status(status(counter=counter)), t)
    assert parser.stats.lost_frames == 2 and "2 status frame(s) lost" in notes[0]
    _, notes = parser.feed(encode_status(status(counter=255)), 5.0)
    assert parser.stats.lost_frames == 2 + 240
    _, notes = parser.feed(encode_status(status(counter=0)), 6.0)  # wraps: no gap
    assert notes == [] and parser.stats.board_restarts == 0
    _, notes = parser.feed(encode_status(status(counter=0)), 7.0)  # 0 again: a restart
    assert parser.stats.board_restarts == 1 and notes[0].startswith("board restart")
    parser.feed(encode_status(status(counter=1)), 8.0)
    assert parser.stats.lost_frames == 242


def test_no_gap_is_counted_across_a_long_silence_or_a_reconnect():
    parser = StreamParser()
    parser.feed(encode_status(status(counter=5)), 0.0)
    parser.feed(encode_status(status(counter=9)), 120.0)
    assert parser.stats.lost_frames == 0
    parser.reset()
    parser.feed(encode_status(status(counter=200)), 121.0)
    assert parser.stats.lost_frames == 0


def test_acks_are_parsed_between_status_frames_including_unsolicited_malformed_ones():
    parser = StreamParser()
    data = (encode_status(status(counter=1)) + encode_ack(0, 0, 0, ACK_MALFORMED)
            + encode_ack(OP_SET, 3, 80, ACK_OK) + encode_status(status(counter=2)))
    events, _ = parser.feed(data, 0.0)
    assert events == [status(counter=1), Ack(0, 0, 0, ACK_MALFORMED), Ack(OP_SET, 3, 80, ACK_OK), status(counter=2)]
    bad = bytearray(encode_ack(OP_SET, 3, 80, ACK_OK))
    bad[6] ^= 1
    events, _ = parser.feed(bytes(bad), 0.1)
    assert events == [] and parser.stats.bad_checksum == 1


def test_a_v1_board_is_a_version_mismatch():
    parser = StreamParser()
    v1 = bytes([0xFA, 0x09, 0x29, 0x01, 0x38, 0x01, 0x02, 0x01, 0xFC])
    events, _ = parser.feed(v1 * 3, 0.0)
    assert events == [] and parser.stats.v1_frames == 3 and parser.version_mismatch
    parser.feed(encode_status(status(counter=1)), 1.0)
    assert not parser.version_mismatch


def test_an_unknown_version_is_a_version_mismatch():
    parser = StreamParser()
    events, _ = parser.feed(encode_status(status(counter=1), version=3), 0.0)
    assert events == [] and parser.stats.wrong_version == 1 and parser.version_mismatch


def test_parameter_rules():
    good = {THRESHOLD_HIGH.id: 2120, THRESHOLD_LOW.id: 2000, CHARGER_POWER_THRES.id: 50}
    assert parameter_problem(good) is None
    assert parameter_problem({**good, THRESHOLD_HIGH.id: 2148, THRESHOLD_LOW.id: 2148}) is None
    assert "outside" in parameter_problem({**good, THRESHOLD_HIGH.id: 1947})
    assert "outside" in parameter_problem({**good, THRESHOLD_LOW.id: 2149})
    assert "outside" in parameter_problem({**good, CHARGER_POWER_THRES.id: 9})
    assert "above" in parameter_problem({**good, THRESHOLD_HIGH.id: 1990})


def test_the_fake_board_speaks_the_protocol():
    board = FakeBoard()
    try:
        board.charging_power_raw = 450
        board.charger_status, board.operating_mode = 1, 2
        events, _ = StreamParser().feed(board.frame(1) + board.frame(1), 0.0)
        assert [(e.counter, e.charging_power_x10, e.gripper_status, e.defaults_in_effect) for e in events] == [
            (0, 450, 1, True), (1, 450, 1, True)]
        v1 = FakeBoard(protocol=1)
        try:
            parser = StreamParser()
            parser.feed(v1.frame(1), 0.0)
            assert parser.version_mismatch
        finally:
            v1.close()
    finally:
        board.close()


def test_the_moving_average_keeps_the_last_samples():
    average = MovingAverage(3)
    assert [average.add(value) for value in (3.0, 6.0, 9.0, 12.0)] == [3.0, 4.5, 6.0, 9.0]
