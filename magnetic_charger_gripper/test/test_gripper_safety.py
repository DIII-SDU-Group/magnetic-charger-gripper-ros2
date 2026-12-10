"""The driver's command state and OPEN gate (no ROS).

Every test asserts on the exact commands written to the board: a perched
aircraft hangs disarmed under the line, held only by the gripper, so OPEN
must never be written unless the board already reports OPEN, PX4 reports the
aircraft in flight with upward thrust, or the bench override is in its window.
"""

from __future__ import annotations

import itertools
import random
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from magnetic_charger_gripper import gripper_safety as gs  # noqa: E402
from magnetic_charger_gripper.gripper_safety import (  # noqa: E402
    COMMAND_CLOSE,
    COMMAND_OPEN,
    COMMAND_UNKNOWN,
    GRIPPER_STATUS_CLOSED as CLOSED,
    GRIPPER_STATUS_OPEN as OPEN,
    RESPONSE_ERROR,
    RESPONSE_INVALID_COMMAND,
    RESPONSE_REFUSED,
    RESPONSE_SUCCESS,
    GripperController,
    Px4State,
)

ARMED, DISARMED = 2, 1
HOVER = 0.8


class Board:
    """Records every command written; can be told to fail."""

    def __init__(self):
        self.writes: list[str] = []
        self.fail = False

    def __call__(self, command: str) -> None:
        if self.fail:
            raise OSError("write failed: [Errno 5] Input/output error")
        self.writes.append(command)


def make(feedback=True):
    board = Board()
    px4 = Px4State()
    controller = GripperController(board, feedback=feedback, px4=px4)
    return controller, board, px4


def flying(px4: Px4State, now: float, thrust: float = HOVER, acceleration_up: float = 0.0):
    px4.on_vehicle_status(ARMED, now)
    px4.on_land_detected(False, False, False, False, now)
    px4.on_position_setpoint(-thrust, -acceleration_up, now)


def on_ground(px4: Px4State, now: float):
    px4.on_vehicle_status(DISARMED, now)
    px4.on_land_detected(True, True, True, False, now)
    # PX4 before take-off: idle thrust and a large downward acceleration.
    px4.on_position_setpoint(-0.12, 100.0, now)


def perched(px4: Px4State, now: float):
    """Disarmed and hanging on the cable: PX4 reports landed."""
    on_ground(px4, now)


# --------------------------------------------------------------- start-up

def test_nothing_is_written_before_the_first_frame():
    controller, board, px4 = make()
    on_ground(px4, 0.0)
    controller.link_opened(0.0)
    for step in range(20):
        controller.tick(step * 0.5)
    assert board.writes == []
    assert controller.command == COMMAND_UNKNOWN
    assert controller.state(10.0).board_status == gs.BOARD_STATUS_UNKNOWN
    assert controller.state(10.0).board_frame_age_s == -1.0


def test_a_closed_frame_sets_close_and_only_close_is_written():
    controller, board, px4 = make()
    perched(px4, 0.0)
    controller.link_opened(0.0)
    controller.board_frame(CLOSED, 0.2)
    assert controller.command == COMMAND_CLOSE and controller.command_source == "board"
    for step in range(10):
        controller.tick(0.5 + step * 0.5)
        controller.board_frame(CLOSED, 0.5 + step * 0.5)
        perched(px4, 0.5 + step * 0.5)
    assert set(board.writes) == {"close"} and len(board.writes) == 10


def test_an_open_frame_sets_open():
    controller, board, px4 = make()
    on_ground(px4, 0.0)
    controller.link_opened(0.0)
    controller.board_frame(OPEN, 0.1)
    controller.tick(0.5)
    assert controller.command == COMMAND_OPEN and board.writes == ["open"]


def test_an_unknown_gripper_status_sets_nothing_and_writes_nothing():
    controller, board, px4 = make()
    perched(px4, 0.0)
    controller.link_opened(0.0)
    controller.board_frame(7, 0.1)
    controller.tick(0.5)
    assert controller.command == COMMAND_UNKNOWN and board.writes == []
    code, message = controller.request("open", 0.6)
    assert code == RESPONSE_REFUSED and "status 7" in message and board.writes == []


@pytest.mark.parametrize("seed", range(40))
def test_restart_and_lifecycle_cycles_while_latched_never_write_open(seed):
    """configure/activate/deactivate/cleanup/error/serial-error cycles on a perched aircraft."""
    rng = random.Random(seed)
    board = Board()
    px4 = Px4State()
    now = 0.0
    controller = None
    for _ in range(60):
        now += rng.uniform(0.05, 1.5)
        perched(px4, now)
        action = rng.choice(["new_process", "activate", "deactivate", "error", "frame", "tick", "tick",
                             "serial_error", "reconnect", "open_request", "close_request", "stale"])
        if action == "new_process" or controller is None:
            controller = GripperController(board, px4=px4)  # configure: UNKNOWN
            controller.link_opened(now)  # activate
        elif action == "activate":
            controller.link_opened(now)
        elif action in ("deactivate", "error"):
            controller.link_closed(now)
        elif action == "frame":
            controller.board_frame(CLOSED, now)
        elif action == "tick":
            controller.tick(now)
        elif action == "serial_error":
            board.fail = True
            controller.tick(now)
            board.fail = False
        elif action == "reconnect":
            controller.link_opened(now)
        elif action == "open_request":
            code, _ = controller.request("open", now)
            assert code in (RESPONSE_REFUSED, RESPONSE_ERROR)
        elif action == "close_request":
            controller.request("close", now)
        elif action == "stale":
            now += 5.0
            perched(px4, now)
            controller.tick(now)
    assert "open" not in board.writes


def test_a_serial_error_stops_writing_until_a_fresh_frame():
    controller, board, px4 = make()
    perched(px4, 0.0)
    controller.link_opened(0.0)
    controller.board_frame(CLOSED, 0.1)
    board.fail = True
    controller.tick(0.5)
    assert not controller.link_up
    board.fail = False
    controller.tick(1.0)
    assert board.writes == []
    controller.link_opened(2.0)
    controller.tick(2.5)
    assert board.writes == []  # reopened, but no frame yet
    controller.board_frame(CLOSED, 2.6)
    controller.tick(3.0)
    assert board.writes == ["close"]
    assert controller.command == COMMAND_CLOSE


def test_after_a_reconnect_a_closed_board_wins_over_a_commanded_open():
    """OPEN commanded on the ground, link lost, the board reports CLOSED after reconnecting."""
    controller, board, px4 = make()
    on_ground(px4, 0.0)
    controller.link_opened(0.0)
    controller.board_frame(OPEN, 0.1)
    assert controller.command == COMMAND_OPEN
    controller.link_lost("unplugged", 1.0)
    perched(px4, 5.0)
    controller.link_opened(5.0)
    controller.board_frame(CLOSED, 5.1)
    assert controller.command == COMMAND_CLOSE
    assert "withdrawn" in controller.last_refusal_reason
    controller.tick(5.5)
    assert board.writes == ["close"]


# ------------------------------------------------------------------- OPEN

@pytest.mark.parametrize(
    "setup, phrase",
    [
        (lambda px4, t: perched(px4, t), "disarmed"),
        (lambda px4, t: (flying(px4, t), px4.on_land_detected(True, False, False, False, t)), "landed"),
        (lambda px4, t: (flying(px4, t), px4.on_land_detected(False, True, False, False, t)), "maybe landed"),
        (lambda px4, t: (flying(px4, t), px4.on_land_detected(False, False, True, False, t)), "ground contact"),
        (lambda px4, t: (flying(px4, t), px4.on_land_detected(False, False, False, True, t)), "free fall"),
        (lambda px4, t: flying(px4, t, thrust=0.12), "below 0.15"),
        (lambda px4, t: flying(px4, t, thrust=0.5, acceleration_up=-0.5 * gs.GRAVITY), "below 70% of its hover thrust"),
        (lambda px4, t: flying(px4, t, thrust=0.12, acceleration_up=-100.0), "below 0.15"),
        (lambda px4, t: flying(px4, t, thrust=0.3, acceleration_up=-100.0), "no flight thrust"),
        (lambda px4, t: flying(px4, t, thrust=float("nan")), "not finite"),
        (lambda px4, t: flying(px4, t - 3.0), "vehicle status is 3.0 s old"),
        (lambda px4, t: (flying(px4, t), px4.on_land_detected(False, False, False, False, t - 2.6)), "land detector sample is 2.6 s old"),
        (lambda px4, t: (flying(px4, t), px4.on_position_setpoint(-HOVER, 0.0, t - 1.2)), "thrust setpoint is 1.2 s old"),
        (lambda px4, t: None, "no PX4 vehicle status"),
        (lambda px4, t: px4.on_vehicle_status(ARMED, t), "no PX4 land detector"),
        (lambda px4, t: (px4.on_vehicle_status(ARMED, t), px4.on_land_detected(False, False, False, False, t)), "no PX4 thrust setpoint"),
    ],
)
def test_open_is_refused_while_the_board_reports_closed(setup, phrase):
    controller, board, px4 = make()
    controller.link_opened(10.0)
    controller.board_frame(CLOSED, 10.0)
    setup(px4, 10.0)
    code, message = controller.request("open", 10.0)
    assert code == RESPONSE_REFUSED
    assert phrase in message and "CLOSED" in message
    assert controller.last_refusal_reason == message
    assert controller.command == COMMAND_CLOSE
    controller.tick(10.5)
    assert "open" not in board.writes


def test_open_is_refused_when_the_board_status_is_stale_even_if_it_said_open():
    controller, board, px4 = make()
    perched(px4, 0.0)
    controller.link_opened(0.0)
    controller.board_frame(OPEN, 0.0)
    controller.request("close", 0.1)
    perched(px4, 3.0)
    code, message = controller.request("open", 3.0)
    assert code == RESPONSE_REFUSED and "3.0 s old" in message
    assert board.writes == ["close"]


def test_open_on_a_board_that_reports_open_is_allowed_on_the_ground():
    """No-op (or disarming an armed, unlatched magnet): nothing can fall."""
    controller, board, px4 = make()
    on_ground(px4, 0.0)
    controller.link_opened(0.0)
    controller.board_frame(OPEN, 0.0)
    assert controller.request("close", 0.2) == (RESPONSE_SUCCESS, "")
    controller.board_frame(OPEN, 1.0)
    on_ground(px4, 1.0)
    assert controller.request("open", 1.2) == (RESPONSE_SUCCESS, "")
    assert board.writes == ["close", "open"]
    assert controller.command == COMMAND_OPEN and controller.command_source == "command"


def test_one_open_frame_is_not_trusted_by_the_open_gate():
    """2026-12-08: the board's status flickers; one OPEN frame between CLOSED
    frames must not let an OPEN through to a latched gripper."""
    controller, board, px4 = make()
    perched(px4, 0.0)
    controller.link_opened(0.0)
    controller.board_frame(CLOSED, 0.0)
    controller.board_frame(OPEN, 1.0)  # a flicker
    perched(px4, 1.1)
    code, message = controller.request("open", 1.1)
    assert code == RESPONSE_REFUSED and "not yet confirmed" in message
    controller.board_frame(CLOSED, 2.0)
    controller.board_frame(OPEN, 3.0)
    controller.board_frame(OPEN, 4.0)
    perched(px4, 4.1)
    assert controller.request("open", 4.1) == (RESPONSE_SUCCESS, "")
    assert board.writes.count("open") == 1


def test_open_is_accepted_in_flight_with_upward_thrust_and_confirmed_by_the_board():
    controller, board, px4 = make()
    perched(px4, 0.0)
    controller.link_opened(0.0)
    controller.board_frame(CLOSED, 0.0)
    # Leave Cable: armed, pushing up against the cable (acceleration up).
    flying(px4, 5.0, thrust=0.9, acceleration_up=1.0)
    assert controller.request("open", 5.0) == (RESPONSE_SUCCESS, "")
    assert board.writes == ["open"]
    assert controller.state(5.0).open_pending
    flying(px4, 5.5, thrust=0.85)
    controller.tick(5.5)
    controller.board_frame(CLOSED, 5.6)  # the frame was composed before the release
    controller.tick(6.0)
    controller.board_frame(OPEN, 6.4)
    assert not controller.state(6.4).open_pending
    assert board.writes == ["open", "open", "open"]
    # Later, landed on the ground: the board reports OPEN, OPEN is kept.
    on_ground(px4, 20.0)
    controller.board_frame(OPEN, 20.0)
    controller.tick(20.1)
    assert board.writes[-1] == "open" and controller.command == COMMAND_OPEN


def test_an_unconfirmed_open_is_withdrawn_when_px4_stops_reporting_flight():
    controller, board, px4 = make()
    controller.link_opened(0.0)
    controller.board_frame(CLOSED, 0.0)
    flying(px4, 1.0, thrust=0.9, acceleration_up=1.0)
    assert controller.request("open", 1.0)[0] == RESPONSE_SUCCESS
    # The push failed: PX4 disarms on the cable before the board releases.
    perched(px4, 1.4)
    controller.tick(1.5)
    assert controller.command == COMMAND_CLOSE and controller.command_source == "withdrawn"
    assert "withdrawn" in controller.last_refusal_reason and "disarmed" in controller.last_refusal_reason
    assert board.writes == ["open", "close"]
    for step in range(10):
        controller.board_frame(CLOSED, 2.0 + step)
        perched(px4, 2.0 + step)
        controller.tick(2.0 + step)
    assert board.writes.count("open") == 1


def test_a_closed_frame_withdraws_an_open_that_the_gate_no_longer_allows():
    controller, board, px4 = make()
    controller.link_opened(0.0)
    controller.board_frame(CLOSED, 0.0)
    flying(px4, 1.0)
    controller.request("open", 1.0)
    px4.on_land_detected(True, True, True, False, 1.2)
    controller.board_frame(CLOSED, 1.3)
    assert controller.command == COMMAND_CLOSE
    controller.tick(1.5)
    assert board.writes == ["open", "close"]


def test_an_open_the_board_does_not_confirm_is_reported():
    controller, board, px4 = make()
    controller.link_opened(0.0)
    controller.board_frame(CLOSED, 0.0)
    flying(px4, 1.0)
    controller.request("open", 1.0)
    for step in range(1, 8):
        t = 1.0 + step * 0.5
        flying(px4, t)
        controller.board_frame(CLOSED, t)
        controller.tick(t)
    assert controller.state(4.5).open_verification_failed
    assert "not confirmed" in controller.last_refusal_reason
    assert controller.command == COMMAND_OPEN  # still flying with thrust: keep commanding OPEN


def test_close_is_always_accepted():
    controller, board, px4 = make()
    perched(px4, 0.0)
    controller.link_opened(0.0)
    controller.board_frame(CLOSED, 0.0)
    assert controller.request("close", 0.1) == (RESPONSE_SUCCESS, "")
    flying(px4, 1.0)
    assert controller.request("close", 1.0) == (RESPONSE_SUCCESS, "")
    assert board.writes == ["close", "close"]


def test_close_before_the_board_reports_is_recorded_and_sent_after_the_first_frame():
    controller, board, px4 = make()
    on_ground(px4, 0.0)
    controller.link_opened(0.0)
    code, message = controller.request("close", 0.1)
    assert code == RESPONSE_ERROR and "not sent" in message
    assert board.writes == []
    controller.board_frame(OPEN, 0.5)  # armed, not latched: CLOSE is kept
    assert controller.command == COMMAND_CLOSE
    controller.tick(1.0)
    assert board.writes == ["close"]


def test_open_while_the_link_is_down_is_an_error_and_writes_nothing():
    controller, board, px4 = make()
    flying(px4, 0.0)
    code, message = controller.request("open", 0.0)
    assert code == RESPONSE_ERROR and "link is down" in message
    controller.link_opened(0.1)
    code, message = controller.request("open", 0.2)
    assert code == RESPONSE_ERROR and "no status frame" in message
    assert board.writes == []


def test_a_failed_write_answers_error():
    controller, board, px4 = make()
    perched(px4, 0.0)
    controller.link_opened(0.0)
    controller.board_frame(CLOSED, 0.0)
    board.fail = True
    code, message = controller.request("close", 0.1)
    assert code == RESPONSE_ERROR and "link lost" in message
    assert not controller.link_up


def test_an_invalid_command_is_rejected():
    controller, _, _ = make()
    assert controller.request("toggle", 0.0)[0] == RESPONSE_INVALID_COMMAND


# ------------------------------------------------------------------ bench

def bench_ready(feedback=True):
    controller, board, px4 = make(feedback)
    on_ground(px4, 0.0)
    controller.link_opened(0.0)
    if feedback:
        controller.board_frame(CLOSED, 0.0)  # a test conductor latched by hand
    return controller, board, px4


def test_the_bench_override_opens_once_on_a_disarmed_landed_aircraft():
    controller, board, px4 = bench_ready()
    code, message = controller.bench_open(None, 0.1)
    assert (code, message) == (RESPONSE_SUCCESS, "")
    assert board.writes == ["open"] and controller.command_source == "bench"
    # Within the window the board still reports CLOSED: keep OPEN.
    on_ground(px4, 1.0)
    controller.board_frame(CLOSED, 1.0)
    controller.tick(1.0)
    assert board.writes == ["open", "open"]
    controller.board_frame(OPEN, 2.0)
    controller.tick(2.5)
    assert board.writes[-1] == "open" and controller.command == COMMAND_OPEN


def test_the_bench_window_expires_and_the_open_is_withdrawn_when_the_board_stays_closed():
    controller, board, px4 = bench_ready()
    controller.bench_open(None, 0.0)
    for step in range(1, 10):
        t = step * 0.5
        on_ground(px4, t)
        controller.board_frame(CLOSED, t)
        controller.tick(t)
    assert controller.command == COMMAND_CLOSE
    assert board.writes[-1] == "close"
    # Single use: a later plain OPEN is refused again.
    assert controller.request("open", 5.0)[0] == RESPONSE_REFUSED


@pytest.mark.parametrize(
    "setup, context, phrase",
    [
        (lambda px4, t: px4.on_vehicle_status(ARMED, t), None, "armed"),
        (lambda px4, t: px4.on_land_detected(False, False, False, False, t), None, "does not report the aircraft landed"),
        (lambda px4, t: px4.on_vehicle_status(DISARMED, t - 3.0), None, "vehicle status is 3.0 s old"),
        (lambda px4, t: px4.on_land_detected(True, True, True, False, t - 3.0), None, "land detector sample is 3.0 s old"),
        # The integrator's bench interlock (bench_interlock.py) names its own reasons.
        (lambda px4, t: None, "the state estimate puts the aircraft on the cable", "on the cable"),
        (lambda px4, t: None, "the cable mission mode cable_charging is active", "cable_charging"),
    ],
)
def test_the_bench_override_is_refused(setup, context, phrase):
    controller, board, px4 = bench_ready()
    on_ground(px4, 10.0)
    setup(px4, 10.0)
    code, message = controller.bench_open(context, 10.0)
    assert code == RESPONSE_REFUSED and phrase in message and message.startswith("bench OPEN refused")
    assert board.writes == []


def test_the_bench_override_is_refused_after_a_cable_landing_until_a_ground_disarm():
    controller, board, px4 = make()
    flying(px4, 0.0, thrust=0.9, acceleration_up=0.5)
    controller.link_opened(0.0)
    controller.board_frame(OPEN, 0.0)
    controller.request("close", 0.1)
    controller.board_frame(CLOSED, 1.0)  # latched while armed: a cable landing
    assert controller.cable_latch_in_flight
    perched(px4, 5.0)  # disarmed on the cable; an interlock may (wrongly) say on the ground
    code, message = controller.bench_open(None, 5.0)
    assert code == RESPONSE_REFUSED and "cable landing" in message
    # Leave Cable, fly, land on the ground and disarm with the gripper OPEN.
    flying(px4, 10.0)
    assert controller.request("open", 10.0)[0] == RESPONSE_SUCCESS
    controller.board_frame(OPEN, 10.8)
    on_ground(px4, 60.0)
    controller.board_frame(OPEN, 60.0)
    assert not controller.cable_latch_in_flight
    controller.request("close", 61.0)
    controller.board_frame(CLOSED, 62.0)  # a test conductor latched by hand, disarmed
    assert not controller.cable_latch_in_flight
    on_ground(px4, 62.0)
    assert controller.bench_open(None, 62.0)[0] == RESPONSE_SUCCESS


def test_the_bench_override_needs_the_board_link():
    controller, board, px4 = make()
    on_ground(px4, 0.0)
    controller.link_opened(0.0)
    assert controller.bench_open(None, 0.1)[0] == RESPONSE_ERROR
    assert board.writes == []


# ------------------------------------------------------------ no feedback

def test_without_feedback_nothing_is_written_until_a_command():
    controller, board, px4 = make(feedback=False)
    perched(px4, 0.0)
    controller.link_opened(0.0)
    for step in range(5):
        controller.tick(step * 0.5)
    assert board.writes == [] and controller.command == COMMAND_UNKNOWN
    code, message = controller.request("open", 3.0)
    assert code == RESPONSE_REFUSED and "no status feedback" in message
    assert controller.request("close", 3.1)[0] == RESPONSE_SUCCESS
    controller.tick(3.5)
    assert board.writes == ["close", "close"]
    flying(px4, 4.0)
    assert controller.request("open", 4.0)[0] == RESPONSE_SUCCESS
    perched(px4, 5.0)
    controller.tick(5.0)  # no feedback: no withdrawal, the accepted OPEN stays
    assert board.writes[-1] == "open"


# ------------------------------------------------------------------ state

def test_the_published_state_follows_the_board_and_ages():
    controller, board, px4 = make()
    perched(px4, 0.0)
    controller.link_opened(0.0)
    controller.board_frame(CLOSED, 1.0)
    state = controller.state(1.5)
    assert (state.command, state.board_status) == (COMMAND_CLOSE, CLOSED)
    assert state.board_frame_age_s == pytest.approx(0.5)
    assert state.last_command_time == 1.0
    assert controller.state(4.0).board_status == gs.BOARD_STATUS_UNKNOWN
    assert controller.take_dirty() and not controller.take_dirty()


def test_hover_fraction_uses_px4s_own_hover_thrust():
    px4 = Px4State()
    flying(px4, 0.0, thrust=0.8 * 0.75, acceleration_up=-0.25 * gs.GRAVITY)
    assert px4.flight_with_thrust_problem(0.0) is None
    flying(px4, 0.0, thrust=0.8 * 0.65, acceleration_up=-0.35 * gs.GRAVITY)
    assert "hover thrust 0.80" in px4.flight_with_thrust_problem(0.0)


def test_every_short_command_sequence_on_a_perched_aircraft_never_writes_open():
    """Exhaustive over 5-step sequences of the node's events on a disarmed, perched aircraft."""
    events = ["frame", "tick", "open", "close", "lost", "reopen", "bench"]
    for sequence in itertools.product(events, repeat=5):
        controller, board, px4 = make()
        perched(px4, 0.0)
        controller.link_opened(0.0)
        controller.board_frame(CLOSED, 0.0)
        controller.board_frame(CLOSED, 0.0)
        controller.cable_latch_in_flight = True  # it landed on the cable
        for index, event in enumerate(sequence, start=1):
            t = index * 0.4
            perched(px4, t)
            if event == "frame":
                controller.board_frame(CLOSED, t)
            elif event == "tick":
                controller.tick(t)
            elif event in ("open", "close"):
                controller.request(event, t)
            elif event == "lost":
                controller.link_lost("test", t)
            elif event == "reopen":
                controller.link_opened(t)
            elif event == "bench":
                controller.bench_open(None, t)
        assert "open" not in board.writes, sequence


# ------------------------------------------------------ operator override

class Logs:
    def __init__(self):
        self.lines: list[tuple[str, str]] = []

    def logger(self, level):
        return lambda text: self.lines.append((level, text))


def make_logged():
    board, px4, logs = Board(), Px4State(), Logs()
    controller = GripperController(board, px4=px4, info=logs.logger("info"), warn=logs.logger("warn"),
                                   error=logs.logger("error"))
    return controller, board, px4, logs


def test_the_operator_override_opens_a_latched_gripper_on_a_disarmed_aircraft_with_a_warn():
    controller, board, px4, logs = make_logged()
    perched(px4, 0.0)
    controller.link_opened(0.0)
    controller.board_frame(CLOSED, 0.1)
    code, message = controller.request("open", 0.2, operator_override=True)
    assert code == RESPONSE_SUCCESS and board.writes == ["open"]
    assert controller.command == COMMAND_OPEN and controller.command_source == "operator" and controller.open_override
    assert message.startswith("OPEN sent as an operator override (GUI); overrode: ")
    assert "the board reports the gripper CLOSED (latched)" in message and "PX4 reports the aircraft disarmed" in message
    warns = [text for level, text in logs.lines if level == "warn"]
    assert len(warns) == 1 and "OPERATOR OVERRIDE" in warns[0]
    assert "CLOSED (latched)" in warns[0] and "PX4 reports the aircraft disarmed" in warns[0]
    assert controller.last_refusal_reason == ""


def test_an_overridden_open_is_never_withdrawn_and_stays_until_a_close():
    controller, board, px4 = make()
    perched(px4, 0.0)
    controller.link_opened(0.0)
    controller.board_frame(CLOSED, 0.1)
    assert controller.request("open", 0.2, operator_override=True)[0] == RESPONSE_SUCCESS
    # The board keeps reporting CLOSED, PX4 stays disarmed and landed, frames
    # go stale and come back, the link drops and reopens: the operator's OPEN
    # is resent and never turned into CLOSE.
    t = 0.2
    for step in range(30):
        t += 0.5
        perched(px4, t)
        if not 15 <= step <= 22:  # 4 s without a frame: the board status goes stale
            controller.board_frame(CLOSED, t)
        if step == 12:
            controller.link_lost("test", t)
            controller.link_opened(t)
        controller.tick(t)
        assert controller.command == COMMAND_OPEN, step
    assert "close" not in board.writes and board.writes.count("open") > 20
    assert "withdrawn" not in controller.last_refusal_reason
    assert controller.state(t).open_verification_failed  # the board never released: reported
    assert "not confirmed" in controller.last_refusal_reason
    # A refused OPEN from a gated (automated) caller changes nothing.
    assert controller.request("open", t)[0] == RESPONSE_REFUSED
    assert controller.command == COMMAND_OPEN and controller.open_override
    # Only a CLOSE ends it, and the gate applies again from then on.
    assert controller.request("close", t + 0.1)[0] == RESPONSE_SUCCESS
    assert controller.command == COMMAND_CLOSE and not controller.open_override
    assert board.writes[-1] == "close"
    assert controller.request("open", t + 0.2)[0] == RESPONSE_REFUSED and board.writes[-1] == "close"


def test_an_overridden_open_is_kept_after_the_board_reports_open_and_closes_again():
    controller, board, px4 = make()
    perched(px4, 0.0)
    controller.link_opened(0.0)
    controller.board_frame(CLOSED, 0.1)
    controller.request("open", 0.2, operator_override=True)
    controller.board_frame(OPEN, 1.0)
    controller.board_frame(CLOSED, 2.0)
    controller.tick(2.1)
    assert controller.command == COMMAND_OPEN and board.writes[-1] == "open"


def test_the_operator_override_needs_the_board_link_and_records_nothing_without_it():
    controller, board, px4 = make()
    perched(px4, 0.0)
    code, message = controller.request("open", 0.1, operator_override=True)
    assert code == RESPONSE_ERROR and message.startswith("operator OPEN not sent")
    controller.link_opened(0.2)
    code, _ = controller.request("open", 0.3, operator_override=True)
    assert code == RESPONSE_ERROR and controller.command == COMMAND_UNKNOWN and board.writes == []
    # The first frame is adopted as before: no OPEN was kept for later.
    controller.board_frame(CLOSED, 0.4)
    controller.tick(0.5)
    assert controller.command == COMMAND_CLOSE and board.writes == ["close"]


def test_an_operator_open_the_gate_allows_logs_no_override():
    controller, board, px4, logs = make_logged()
    on_ground(px4, 0.0)
    controller.link_opened(0.0)
    controller.board_frame(OPEN, 0.1)
    controller.board_frame(OPEN, 1.1)
    on_ground(px4, 1.1)
    code, message = controller.request("open", 1.2, operator_override=True)
    assert code == RESPONSE_SUCCESS and message.endswith("the OPEN gate holds")
    assert not [text for level, text in logs.lines if level == "warn"]


def test_the_operator_close_is_a_close():
    controller, board, px4 = make()
    perched(px4, 0.0)
    controller.link_opened(0.0)
    controller.board_frame(OPEN, 0.1)
    assert controller.request("close", 0.2, operator_override=True) == (RESPONSE_SUCCESS, "")
    assert controller.command == COMMAND_CLOSE and controller.command_source == "operator"
    assert board.writes == ["close"]


def test_without_the_override_a_perched_aircraft_is_still_refused():
    # Automated callers send no override: unchanged gate.
    controller, board, px4 = make()
    perched(px4, 0.0)
    controller.link_opened(0.0)
    controller.board_frame(CLOSED, 0.1)
    for now in (0.2, 0.3):
        code, message = controller.request("open", now)
        assert code == RESPONSE_REFUSED and message.startswith("OPEN refused:")
    assert controller.request("open", 0.4, operator_override=False)[0] == RESPONSE_REFUSED
    assert board.writes == [] and controller.command == COMMAND_CLOSE and not controller.open_override


@pytest.mark.parametrize("seed", range(20))
def test_a_restart_after_an_operator_open_adopts_the_board_and_writes_no_open(seed):
    """A node restart forgets the operator's OPEN: the new process adopts the
    board's CLOSED and never writes OPEN while perched."""
    rng = random.Random(seed)
    board, px4 = Board(), Px4State()
    perched(px4, 0.0)
    first = GripperController(board, px4=px4)
    first.link_opened(0.0)
    first.board_frame(CLOSED, 0.1)
    first.request("open", 0.2, operator_override=True)
    restart_writes = len(board.writes)
    controller = GripperController(board, px4=px4)  # the restarted process
    controller.link_opened(1.0)
    now = 1.0
    for _ in range(40):
        now += rng.uniform(0.05, 1.0)
        perched(px4, now)
        action = rng.choice(["frame", "tick", "tick", "open", "lost", "reopen"])
        if action == "frame":
            controller.board_frame(CLOSED, now)
        elif action == "tick":
            controller.tick(now)
        elif action == "open":
            assert controller.request("open", now)[0] in (RESPONSE_REFUSED, RESPONSE_ERROR)
        elif action == "lost":
            controller.link_lost("test", now)
        elif action == "reopen":
            controller.link_opened(now)
    assert "open" not in board.writes[restart_writes:]
    assert not controller.open_override


@pytest.mark.parametrize("expected", [None, "a cable landing is in progress"])
def test_a_latch_while_armed_is_information_during_a_cable_landing_and_a_warning_otherwise(expected):
    """A soak (2026-12-10): every normal cable landing warned about its own latch.
    The integrator's interlock says when a latch while armed is expected
    (bench_interlock.BenchInterlock.expected_latch); the safety rule is the
    same either way (a cable latch until a ground disarm)."""
    board, px4 = Board(), Px4State()
    infos, warns = [], []
    controller = GripperController(board, px4=px4, info=infos.append, warn=warns.append,
                                   expected_latch=lambda now: expected)
    flying(px4, 0.0, thrust=0.9, acceleration_up=0.5)
    controller.link_opened(0.0)
    controller.board_frame(OPEN, 0.0)
    controller.request("close", 0.1)
    controller.board_frame(CLOSED, 1.0)
    controller.board_frame(CLOSED, 2.0)  # logged once
    assert controller.cable_latch_in_flight
    latch_infos = [m for m in infos if "latched while PX4 reports the aircraft armed" in m]
    latch_warns = [m for m in warns if "latched while PX4 reports the aircraft armed" in m]
    if expected:
        assert len(latch_infos) == 1 and expected in latch_infos[0] and latch_warns == []
    else:
        assert latch_infos == [] and len(latch_warns) == 1 and "no cable landing" in latch_warns[0]


def test_a_failing_expected_latch_check_warns_and_keeps_the_latch_rule():
    board, px4 = Board(), Px4State()
    warns = []

    def broken(now):
        raise RuntimeError("no state estimate yet")

    controller = GripperController(board, px4=px4, warn=warns.append, expected_latch=broken)
    flying(px4, 0.0, thrust=0.9, acceleration_up=0.5)
    controller.link_opened(0.0)
    controller.board_frame(OPEN, 0.0)
    controller.request("close", 0.1)
    controller.board_frame(CLOSED, 1.0)
    assert controller.cable_latch_in_flight
    assert any("expected-latch check failed" in m for m in warns)
    assert any("no cable landing" in m for m in warns)
