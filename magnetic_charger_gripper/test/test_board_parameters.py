"""Writing the board's runtime parameters: order, acks, retries, re-sends and
the fallback (board_parameters.py, no ROS)."""

import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from magnetic_charger_gripper import board_parameters as bp  # noqa: E402
from magnetic_charger_gripper.board_parameters import (  # noqa: E402
    STATE_DEFERRED,
    STATE_DEGRADED,
    STATE_IN_SYNC,
    BoardParameterSync,
    threshold_order,
)
from magnetic_charger_gripper.protocol import (  # noqa: E402
    ACK_BAD_CHECKSUM,
    ACK_MALFORMED,
    ACK_OK,
    CHARGER_POWER_THRES,
    CMD_END,
    CMD_START,
    OP_GET,
    OP_SET,
    THRESHOLD_HIGH,
    THRESHOLD_LOW,
    Ack,
    StatusFrame,
    xor_checksum,
)
from magnetic_charger_gripper.testing import FakeBoardParameters  # noqa: E402

HIGH, LOW, POWER = THRESHOLD_HIGH.id, THRESHOLD_LOW.id, CHARGER_POWER_THRES.id


def frame(counter=0, defaults=False, gripper=0):
    return StatusFrame(counter, 2400, 0, 0, 3, gripper, 2048, 0x02 if defaults else 0)


class Board:
    """The firmware's parameter rules behind a perfect or lossy link."""

    def __init__(self):
        self.parameters = FakeBoardParameters()
        self.frames = []
        self.answer = True
        self.ack_status = None  # force a status (bad checksum, malformed)
        self.ack_status_ids = None  # ... only for these ids
        self.pending = []

    def receive(self, data: bytes) -> bool:
        assert len(data) == 7 and data[0] == CMD_START and data[6] == CMD_END
        assert xor_checksum(data[1:5]) == data[5]
        self.frames.append(data)
        op, pid = data[1], data[2]
        value = (data[3] << 8) | data[4]
        if not self.answer:
            return True
        forced = self.ack_status is not None and (self.ack_status_ids is None or pid in self.ack_status_ids)
        status = self.ack_status if forced else (self.parameters.set(pid, value) if op == OP_SET else ACK_OK)
        self.pending.append(Ack(op, pid, self.parameters.values.get(pid, 0), status))
        return True

    def sets(self):
        return [(f[2], (f[3] << 8) | f[4]) for f in self.frames if f[1] == OP_SET]


class Harness:
    def __init__(self, may_send=None):
        self.board = Board()
        self.logs = []
        self.now = 0.0
        self.sync = BoardParameterSync(
            self.board.receive, may_send=may_send or (lambda now: None),
            info=self.logs.append, warn=self.logs.append, error=self.logs.append)

    def run(self, seconds=1.0, step=0.05):
        end = self.now + seconds
        while self.now < end:
            self.sync.tick(self.now)
            for ack in self.board.pending:
                self.sync.on_ack(ack, self.now)
            self.board.pending.clear()
            self.now += step

    def status(self, **kwargs):
        self.sync.on_status(frame(**kwargs), self.now)


def desired(high=2120, low=2000, power=50):
    return {HIGH: high, LOW: low, POWER: power}


@pytest.mark.parametrize("current, wanted", [
    ((2120, 2000), (2200, 2100)),   # both up: HIGH first
    ((2120, 2000), (1960, 1950)),   # both below the current LOW: LOW first
    ((4095, 2148), (1948, 0)),      # extremes
    ((1948, 0), (4095, 2148)),
    ((2148, 2148), (1948, 1948)),
])
def test_the_threshold_order_keeps_low_at_or_below_high_at_every_step(current, wanted):
    high, low = current
    for pid in threshold_order(high, low, *wanted):
        if pid == HIGH:
            high = wanted[0]
        else:
            low = wanted[1]
        assert low <= high


def test_start_reads_the_thresholds_then_sets_all_in_a_safe_order_and_verifies():
    h = Harness()
    assert h.sync.set_desired(desired(1960, 1950, 80)) is None
    h.run()
    assert [f[1] for f in h.board.frames[:2]] == [OP_GET, OP_GET]
    assert h.board.sets() == [(LOW, 1950), (HIGH, 1960), (POWER, 80)]
    assert h.sync.state == STATE_IN_SYNC and h.sync.effective == {HIGH: 1960, LOW: 1950, POWER: 80}
    assert not h.board.parameters.defaults_in_effect


def test_invalid_desired_values_are_refused_before_anything_is_written():
    h = Harness()
    assert "above" in h.sync.set_desired(desired(2000, 2100))
    assert "outside" in h.sync.set_desired(desired(power=5))
    h.run()
    assert h.board.frames == []


def test_defaults_in_effect_resends_everything_even_when_the_values_are_the_defaults():
    h = Harness()
    h.sync.set_desired(desired())
    h.run()
    sets = len(h.board.sets())
    assert sets == 3 and h.sync.state == STATE_IN_SYNC
    h.status(defaults=False)
    h.run()
    assert len(h.board.sets()) == sets
    # The board lost its RAM parameters (brown-out): defaults again.
    h.board.parameters = FakeBoardParameters()
    h.run(3.0)  # past the minimum interval after the last sync
    h.status(defaults=True)
    h.run()
    assert len(h.board.sets()) == 2 * sets and h.sync.state == STATE_IN_SYNC
    assert any("defaults in effect" in line for line in h.logs)


def test_a_board_restart_resends_everything():
    h = Harness()
    h.sync.set_desired(desired(2200, 2100))
    h.run()
    h.board.parameters = FakeBoardParameters()
    h.sync.on_status(frame(counter=0), h.now, board_restarted=True)
    h.run()
    assert h.board.parameters.values == {HIGH: 2200, LOW: 2100, POWER: 50}
    assert h.sync.state == STATE_IN_SYNC


def test_a_live_change_is_written_at_once():
    h = Harness()
    h.sync.set_desired(desired())
    h.run()
    before = len(h.board.frames)
    h.sync.set_desired(desired(power=120))
    h.run(0.2)
    assert h.board.parameters.values[POWER] == 120 and len(h.board.frames) > before


def test_bad_checksum_and_malformed_acks_are_retried():
    h = Harness()
    h.sync.set_desired(desired(power=70))
    h.board.ack_status = ACK_BAD_CHECKSUM
    h.run(0.1)
    h.board.ack_status = ACK_MALFORMED
    h.run(0.1)
    h.board.ack_status = None
    h.run(1.0)
    assert h.sync.state == STATE_IN_SYNC and h.board.parameters.values[POWER] == 70


def test_no_ack_fails_after_the_retries_and_is_retried_with_backoff_without_ever_blocking():
    h = Harness()
    h.board.answer = False
    h.sync.set_desired(desired(power=70))
    deadline = h.now + (bp.ACK_TIMEOUT_S + bp.RETRY_DELAY_S + 0.1) * bp.ATTEMPTS_PER_FRAME * 2
    while h.sync.state != STATE_DEGRADED and h.now < deadline:
        h.run(0.05)
    assert h.sync.state == STATE_DEGRADED
    assert "no ack" in h.sync.message and "in force" in h.sync.message and "retrying in" in h.sync.message
    frames = len(h.board.frames)
    # Each attempt is one frame; at most ATTEMPTS_PER_FRAME per operation before the backoff.
    assert frames <= bp.ATTEMPTS_PER_FRAME * 5
    h.run(1.0)
    assert len(h.board.frames) == frames  # backing off
    h.board.answer = True
    h.run(bp.BACKOFF_INITIAL_S + 2.0)
    assert h.sync.state == STATE_IN_SYNC and h.board.parameters.values[POWER] == 70
    assert h.sync.syncs_failed >= 1 and h.sync.syncs_completed == 1


def test_a_refused_value_reports_the_value_in_force_and_degrades():
    h = Harness()
    h.sync.set_desired(desired())
    h.run()
    # The firmware's own range changed (or the board disagrees): it refuses.
    h.board.ack_status = 1  # out of range
    h.sync.set_desired(desired(power=999))
    h.run(1.0)
    assert h.sync.state == STATE_DEGRADED
    assert "refused 999 (out of range); 50 is in force" in h.sync.message
    assert h.sync.effective[POWER] == 50


def test_unsolicited_malformed_acks_are_counted_and_harmless():
    h = Harness()
    h.sync.set_desired(desired())
    h.run()
    h.sync.on_ack(Ack(0, 0, 0, ACK_MALFORMED), h.now)
    h.sync.on_ack(Ack(OP_SET, POWER, 50, ACK_OK), h.now)  # late duplicate
    assert h.sync.acks_unsolicited == 2 and h.sync.acks_malformed == 1
    assert h.sync.state == STATE_IN_SYNC


def test_writes_are_deferred_while_the_gate_refuses_and_resume_after():
    gate = {"reason": "the board reports the gripper CLOSED"}
    h = Harness(may_send=lambda now: gate["reason"])
    h.sync.set_desired(desired(power=70))
    h.run()
    assert h.board.frames == [] and h.sync.state == STATE_DEFERRED and "CLOSED" in h.sync.message
    gate["reason"] = None
    h.run()
    assert h.sync.state == STATE_IN_SYNC


def test_a_lost_link_aborts_the_sync_and_resends_after():
    h = Harness()
    h.board.answer = False
    h.sync.set_desired(desired(power=70))
    h.run(0.1)
    h.sync.link_lost()
    h.board.answer = True
    h.run()
    assert h.sync.state == STATE_IN_SYNC and h.board.parameters.values[POWER] == 70
