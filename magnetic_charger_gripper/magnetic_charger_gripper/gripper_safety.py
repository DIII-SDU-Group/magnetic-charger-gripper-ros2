"""The driver's command state and OPEN gate (no ROS).

The magnetic gripper can hold a perched aircraft: after a cable landing the
aircraft hangs disarmed under the line, held only by the gripper. The driver
is the single choke point for every command to the board, so these rules live
here (README.md, "Safety rules"):

- Nothing is written to the board before its first valid status frame after
  the link (re)opens. The first frame since start sets the commanded state:
  CLOSED -> CLOSE, OPEN -> OPEN. A (re)start therefore never commands OPEN to
  a latched gripper.
- CLOSE (with the magnetic gripper: "arm"; the board reports OPEN until a
  conducting cable enters and latches) is always accepted.
- OPEN is refused unless the board reports OPEN already (two consecutive
  fresh frames over a board period: one frame is not trusted), or PX4
  reports the aircraft armed and airborne (not landed, maybe_landed,
  ground_contact or in free fall) with upward thrust of at least
  MIN_HOVER_THRUST_FRACTION of PX4's hover thrust, all from fresh samples, or
  a bench override is in its window (``bench_open``).
- An accepted OPEN that the board still reports CLOSED is withdrawn (the
  command goes back to CLOSE) as soon as that gate stops holding, so the node
  never keeps commanding OPEN to a latched gripper on a landed or disarmed
  aircraft by itself.
- The operator's override (``request(..., operator_override=True)``, an
  operator's explicit Open or Close only): the OPEN gate is skipped, a WARN
  names the operator override and the state it overrode, and an overridden
  OPEN is never withdrawn: it stays commanded until a CLOSE (from the operator
  or an automated caller). A node (re)start forgets it and adopts the
  board's state.
- The board must report OPEN within OPEN_CONFIRM_TIMEOUT_S of an accepted
  OPEN; otherwise the verification reports the disagreement.

Times are seconds on a monotonic clock supplied by the caller.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Callable, Optional


# GripperStatus values (what the board reports).
GRIPPER_STATUS_OPEN = 0
GRIPPER_STATUS_CLOSED = 1

# GripperCommandState.command / board_status.
COMMAND_UNKNOWN = 0
COMMAND_OPEN = 1
COMMAND_CLOSE = 2
BOARD_STATUS_UNKNOWN = 255

# GripperCommand / GripperBenchOpen responses.
RESPONSE_SUCCESS = 0
RESPONSE_INVALID_COMMAND = 1
RESPONSE_ERROR = 2
RESPONSE_REFUSED = 4

# The board reports its status once per second; one late or lost frame
# must not make it unknown.
BOARD_FRAME_MAX_AGE_S = 2.5
# The board's OPEN counts for the OPEN gate only when confirmed: this many
# consecutive OPEN frames, no CLOSED frame or longer gap between them, over at
# least this span (2026-12-08: the board's status flickers; one frame is not
# trusted, in either direction).
BOARD_OPEN_CONFIRM_FRAMES = 2
BOARD_OPEN_CONFIRM_SPAN_S = 0.9
# An accepted OPEN must read OPEN on the board within this time.
OPEN_CONFIRM_TIMEOUT_S = 2.5
# PX4 republishes vehicle_status and vehicle_land_detected at least at 1 Hz
# and the position setpoint every control cycle.
PX4_STATUS_MAX_AGE_S = 2.5
PX4_LAND_MAX_AGE_S = 2.5
PX4_SETPOINT_MAX_AGE_S = 1.0
# Normalized upward thrust PX4 must command: above idle (MPC_THR_MIN) ...
MIN_UPWARD_THRUST = 0.15
# ... and at least this fraction of PX4's own hover thrust (MPC_THR_HOVER, or
# the hover thrust estimate when PX4 uses it). PX4 realizes an acceleration
# setpoint a (up) as thrust = hover * (1 + a / g), so its hover thrust is
# thrust / (1 + a / g); 0.7 means PX4 commands at most 0.3 g downwards.
MIN_HOVER_THRUST_FRACTION = 0.7
GRAVITY = 9.80665
# A bench OPEN keeps writing OPEN for this long while the board still reports
# CLOSED (the board needs up to about 2.5 s to report the release).
BENCH_OPEN_WINDOW_S = OPEN_CONFIRM_TIMEOUT_S + 0.5

ARMING_STATE_ARMED = 2  # px4_msgs VehicleStatus.ARMING_STATE_ARMED

COMMAND_NAMES = {COMMAND_UNKNOWN: "unknown", COMMAND_OPEN: "open", COMMAND_CLOSE: "close"}


def _age(now: Optional[float], then: Optional[float]) -> Optional[float]:
    return None if then is None or now is None else max(0.0, now - then)


class Px4State:
    """The PX4 samples the OPEN gate reads, with their receive times.

    ``clock``: the vehicle's time in seconds, on which the samples are stamped
    and their ages measured; None while it is not known (use_sim_time before
    /clock arrives: every sample then counts as missing). The node passes its
    ROS clock under use_sim_time (the simulated vehicle's time, so the ages
    stretch when the simulation runs slower than real time) and the monotonic
    clock otherwise. Without one, the ``now`` arguments are used."""

    def __init__(self, clock: Optional[Callable[[], Optional[float]]] = None) -> None:
        self._clock = clock
        self.arming_state: Optional[int] = None
        self.status_time: Optional[float] = None
        self.landed = self.maybe_landed = self.ground_contact = self.freefall = None
        self.land_time: Optional[float] = None
        self.thrust_up: Optional[float] = None
        self.acceleration_up: Optional[float] = None
        self.setpoint_time: Optional[float] = None

    def _now(self, now: Optional[float]) -> Optional[float]:
        return self._clock() if self._clock is not None else now

    def on_vehicle_status(self, arming_state: int, now: float) -> None:
        self.arming_state = int(arming_state)
        self.status_time = self._now(now)

    def on_land_detected(self, landed: bool, maybe_landed: bool, ground_contact: bool,
                         freefall: bool, now: float) -> None:
        self.landed = bool(landed)
        self.maybe_landed = bool(maybe_landed)
        self.ground_contact = bool(ground_contact)
        self.freefall = bool(freefall)
        self.land_time = self._now(now)

    def on_position_setpoint(self, thrust_z: float, acceleration_z: float, now: float) -> None:
        # NED: up is negative z.
        self.thrust_up = -float(thrust_z)
        self.acceleration_up = -float(acceleration_z)
        self.setpoint_time = self._now(now)

    def setpoint_age(self, now: Optional[float] = None) -> Optional[float]:
        return _age(self._now(now), self.setpoint_time)

    def status_age(self, now: Optional[float] = None) -> Optional[float]:
        return _age(self._now(now), self.status_time)

    def land_age(self, now: Optional[float] = None) -> Optional[float]:
        return _age(self._now(now), self.land_time)

    def armed(self, now: float) -> Optional[bool]:
        """Armed per a fresh vehicle status; None when unknown or stale."""
        age = _age(self._now(now), self.status_time)
        if age is None or age > PX4_STATUS_MAX_AGE_S:
            return None
        return self.arming_state == ARMING_STATE_ARMED

    def _status_problem(self, now: float) -> Optional[str]:
        age = _age(now, self.status_time)
        if age is None:
            return "no PX4 vehicle status received"
        if age > PX4_STATUS_MAX_AGE_S:
            return f"PX4 vehicle status is {age:.1f} s old"
        return None

    def _land_problem(self, now: float) -> Optional[str]:
        age = _age(now, self.land_time)
        if age is None:
            return "no PX4 land detector sample received"
        if age > PX4_LAND_MAX_AGE_S:
            return f"PX4 land detector sample is {age:.1f} s old"
        return None

    def flight_with_thrust_problem(self, now: float) -> Optional[str]:
        """None when PX4 reports flight with upward thrust, else why not."""
        now = self._now(now)
        problem = self._status_problem(now)
        if problem:
            return problem
        if self.arming_state != ARMING_STATE_ARMED:
            return "PX4 reports the aircraft disarmed"
        problem = self._land_problem(now)
        if problem:
            return problem
        for flag, label in ((self.landed, "landed"), (self.maybe_landed, "maybe landed"),
                            (self.ground_contact, "in ground contact"), (self.freefall, "in free fall")):
            if flag:
                return f"PX4 reports the aircraft {label}"
        age = _age(now, self.setpoint_time)
        if age is None:
            return "no PX4 thrust setpoint (vehicle_local_position_setpoint) received"
        if age > PX4_SETPOINT_MAX_AGE_S:
            return f"PX4 thrust setpoint is {age:.1f} s old"
        thrust = self.thrust_up
        acceleration = self.acceleration_up
        if thrust is None or not math.isfinite(thrust):
            return "PX4 thrust setpoint is not finite"
        if thrust < MIN_UPWARD_THRUST:
            return f"PX4 commands upward thrust {thrust:.2f}, below {MIN_UPWARD_THRUST:.2f}"
        if acceleration is None or not math.isfinite(acceleration):
            return "PX4 acceleration setpoint is not finite, so its hover thrust is unknown"
        ratio = 1.0 + acceleration / GRAVITY
        if ratio < MIN_HOVER_THRUST_FRACTION:
            if ratio <= 0.05:
                return (f"PX4 commands {acceleration:.1f} m/s² upward acceleration "
                        "(no flight thrust)")
            hover = thrust / ratio
            return (f"PX4 commands upward thrust {thrust:.2f}, below "
                    f"{MIN_HOVER_THRUST_FRACTION:.0%} of its hover thrust {hover:.2f}")
        return None

    def disarmed_and_landed_problem(self, now: float) -> Optional[str]:
        """None when PX4 reports the aircraft disarmed and landed, else why not."""
        now = self._now(now)
        problem = self._status_problem(now)
        if problem:
            return problem
        if self.arming_state == ARMING_STATE_ARMED:
            return "PX4 reports the aircraft armed"
        problem = self._land_problem(now)
        if problem:
            return problem
        if not self.landed:
            return "PX4 does not report the aircraft landed"
        return None


@dataclass(frozen=True)
class CommandedState:
    command: int
    command_source: str
    last_command_time: Optional[float]
    board_status: int
    board_frame_age_s: float
    last_refusal_reason: str
    open_pending: bool
    open_verification_failed: bool


Logger = Callable[[str], None]


def _noop(_: str) -> None:
    pass


class GripperController:
    """Commanded state, OPEN gate and board writes of the charger/gripper node.

    ``write(command)`` sends "open" or "close" to the board and raises on an
    I/O error. ``feedback`` is False for interfaces without a status stream
    (GPIO, command-only serial, the node's simulation mode): then nothing is
    written until the first command, and OPEN needs PX4's flight gate (or the
    bench override) every time.
    """

    def __init__(
        self,
        write: Callable[[str], None],
        *,
        feedback: bool = True,
        px4: Optional[Px4State] = None,
        info: Logger = _noop,
        warn: Logger = _noop,
        error: Logger = _noop,
        expected_latch: Callable[[float], Optional[str]] = lambda now: None,
    ) -> None:
        self._write = write
        # Why a latch while armed is expected (a cable landing), or None
        # (bench_interlock.BenchInterlock.expected_latch).
        self._expected_latch = expected_latch
        self.feedback = feedback
        self.px4 = px4 if px4 is not None else Px4State()
        self._info, self._warn, self._error = info, warn, error
        self.command = COMMAND_UNKNOWN
        self.command_source = ""
        self.last_command_time: Optional[float] = None
        self.board_status: Optional[int] = None
        self.last_frame_time: Optional[float] = None
        self.open_run_since: Optional[float] = None
        self.open_run_frames = 0
        self.link_up = False
        self.frame_since_link = False
        self.open_requested_at: Optional[float] = None
        self.open_verification_failed = False
        self.bench_until: Optional[float] = None
        self.last_refusal_reason = ""
        self.cable_latch_in_flight = False
        # The commanded OPEN is the operator's override: never withdrawn.
        self.open_override = False
        # Why the link cannot be used although bytes arrive (a board of
        # another protocol version); set by the driver.
        self.link_problem: Optional[str] = None
        self.dirty = True

    # ------------------------------------------------------------------ link
    def link_opened(self, now: float) -> None:
        """The interface is open; with feedback, writes wait for a fresh frame."""
        self.link_up = True
        self.frame_since_link = False
        self.dirty = True
        if not self.feedback:
            self.frame_since_link = True

    def link_closed(self, now: float) -> None:
        """The node closed the interface (deactivate): nothing is written."""
        self.link_up = False
        self.frame_since_link = False
        self.dirty = True

    def link_lost(self, reason: str, now: float) -> None:
        if self.link_up:
            self._error(f"Charger/gripper link lost: {reason}. Nothing is written until the board reports again.")
        self.link_up = False
        self.frame_since_link = False
        self.dirty = True

    def ready(self) -> bool:
        return self.link_up and self.frame_since_link

    # --------------------------------------------------------------- frames
    def board_fresh(self, now: float) -> bool:
        age = _age(now, self.last_frame_time)
        return self.feedback and age is not None and age <= BOARD_FRAME_MAX_AGE_S and self.board_status is not None

    def board_fresh_status(self, now: float) -> Optional[int]:
        return self.board_status if self.board_fresh(now) else None

    def board_open_confirmed(self, now: float) -> bool:
        """The board reports OPEN in BOARD_OPEN_CONFIRM_FRAMES consecutive
        fresh frames over at least BOARD_OPEN_CONFIRM_SPAN_S."""
        return (self.board_fresh_status(now) == GRIPPER_STATUS_OPEN
                and self.open_run_since is not None
                and self.open_run_frames >= BOARD_OPEN_CONFIRM_FRAMES
                and self.last_frame_time is not None
                and self.last_frame_time - self.open_run_since >= BOARD_OPEN_CONFIRM_SPAN_S)

    def board_frame(self, status: int, now: float) -> None:
        """A valid status frame from the board."""
        status = int(status)
        changed = status != self.board_status or not self.frame_since_link
        gap = self.last_frame_time is None or now - self.last_frame_time > BOARD_FRAME_MAX_AGE_S
        if status == GRIPPER_STATUS_OPEN:
            if gap or self.board_status != GRIPPER_STATUS_OPEN or self.open_run_since is None:
                self.open_run_since = now
                self.open_run_frames = 0
            self.open_run_frames += 1
        else:
            self.open_run_since = None
            self.open_run_frames = 0
        self.board_status = status
        self.last_frame_time = now
        self.frame_since_link = True
        if status not in (GRIPPER_STATUS_OPEN, GRIPPER_STATUS_CLOSED):
            # Not a gripper state: the link is alive, but nothing is adopted
            # and OPEN needs PX4's flight gate.
            if changed:
                self._warn(f"Charger/gripper: the board reports unknown gripper status {status}.")
                self.dirty = True
            return
        if self.command == COMMAND_UNKNOWN:
            self._set_command(COMMAND_CLOSE if status == GRIPPER_STATUS_CLOSED else COMMAND_OPEN, "board", now)
            self._info(
                "Charger/gripper: adopted the board's state as the commanded state: "
                f"{COMMAND_NAMES[self.command]} (board reports {'CLOSED' if status == GRIPPER_STATUS_CLOSED else 'OPEN'})."
            )
        if status == GRIPPER_STATUS_CLOSED:
            if self.command == COMMAND_OPEN and not self.open_override:
                problem = self.open_gate_problem(now, include_bench=True)
                if problem:
                    self._withdraw_open(problem, now)
            if self.px4.armed(now):
                if not self.cable_latch_in_flight:
                    try:
                        expected = self._expected_latch(now)
                    except Exception as exc:  # an integrator's check must not stop the controller
                        expected = None
                        self._warn(f"Charger/gripper: the expected-latch check failed: {exc}.")
                    if expected:
                        self._info("Charger/gripper: the gripper latched while PX4 reports the aircraft armed: "
                                   f"a cable landing ({expected}).")
                    else:
                        self._warn("Charger/gripper: the gripper latched while PX4 reports the aircraft armed, "
                                   "with no cable landing in progress.")
                self.cable_latch_in_flight = True
        elif status == GRIPPER_STATUS_OPEN:
            if self.open_requested_at is not None:
                self._info(
                    f"Charger/gripper: the board reports OPEN {now - self.open_requested_at:.2f} s after the OPEN command."
                )
                self.open_requested_at = None
                self.open_verification_failed = False
                self.bench_until = None
            if self.cable_latch_in_flight and self.px4.disarmed_and_landed_problem(now) is None:
                self._info("Charger/gripper: disarmed and landed with the gripper OPEN (ground disarm).")
                self.cable_latch_in_flight = False
        if changed:
            self.dirty = True

    # ----------------------------------------------------------------- gate
    def _board_description(self, now: float) -> str:
        if not self.feedback:
            return "the gripper has no status feedback"
        age = _age(now, self.last_frame_time)
        if age is None or self.board_status is None:
            return "the board has reported no status"
        if age > BOARD_FRAME_MAX_AGE_S:
            return f"the board's last status is {age:.1f} s old"
        if self.board_status == GRIPPER_STATUS_CLOSED:
            return "the board reports the gripper CLOSED (latched)"
        if self.board_status == GRIPPER_STATUS_OPEN:
            return (f"the board reports OPEN in {self.open_run_frames} frame(s), not yet confirmed "
                    f"({BOARD_OPEN_CONFIRM_FRAMES} frames over {BOARD_OPEN_CONFIRM_SPAN_S:.1f} s)")
        return f"the board reports status {self.board_status}"

    def open_gate_problem(self, now: float, *, include_bench: bool = False) -> Optional[str]:
        """None when OPEN may be commanded now, else why not."""
        if self.board_open_confirmed(now):
            return None
        if include_bench and self.bench_until is not None and now <= self.bench_until:
            return None
        problem = self.px4.flight_with_thrust_problem(now)
        if problem is None:
            return None
        return f"{self._board_description(now)} and {problem}"

    # ------------------------------------------------------------- commands
    def request(self, command: str, now: float, *, operator_override: bool = False) -> tuple[int, str]:
        """A gripper command. ``operator_override``: an operator's explicit
        Open or Close (the operator's decision); OPEN then skips the gate."""
        if command == "close":
            return self._request_close(now, operator_override=operator_override)
        if command == "open":
            if operator_override:
                return self._request_operator_open(now)
            return self._request_open(now)
        return RESPONSE_INVALID_COMMAND, f"invalid gripper command {command!r}"

    def _request_close(self, now: float, *, operator_override: bool = False) -> tuple[int, str]:
        self.open_requested_at = None
        self.open_verification_failed = False
        self.bench_until = None
        self._set_command(COMMAND_CLOSE, "operator" if operator_override else "command", now)
        if not self.ready():
            message = ("CLOSE recorded but not sent: " + self._not_ready_reason()
                       + "; it is sent when the board reports")
            self._warn(f"Charger/gripper: {message}.")
            return RESPONSE_ERROR, message
        if not self._send(COMMAND_CLOSE, now):
            return RESPONSE_ERROR, "CLOSE could not be written to the board (link lost)"
        self._info(f"Charger/gripper: CLOSE (arm) sent{' (operator)' if operator_override else ''}.")
        return RESPONSE_SUCCESS, ""

    def _request_open(self, now: float) -> tuple[int, str]:
        if not self.ready():
            message = "OPEN not sent: " + self._not_ready_reason()
            self._error(f"Charger/gripper: {message}.")
            return RESPONSE_ERROR, message
        problem = self.open_gate_problem(now)
        if problem:
            return self._refuse(f"OPEN refused: {problem}", now)
        return self._accept_open("command", now)

    def _request_operator_open(self, now: float) -> tuple[int, str]:
        """The operator's OPEN: past the gate, kept until a CLOSE."""
        if not self.ready():
            message = "operator OPEN not sent: " + self._not_ready_reason()
            self._error(f"Charger/gripper: {message}.")
            return RESPONSE_ERROR, message
        problem = self.open_gate_problem(now)
        if problem:
            message = f"OPEN sent as an operator override (GUI); overrode: {problem}"
            self._warn(f"Charger/gripper: OPERATOR OVERRIDE: OPEN commanded from the GUI; overrode: {problem}.")
        else:
            message = "OPEN sent as an operator override (GUI); the OPEN gate holds"
            self._info(f"Charger/gripper: {message}.")
        code, failure = self._accept_open("operator", now, override=True)
        return (code, message) if code == RESPONSE_SUCCESS else (code, failure)

    def bench_open(self, context_problem: Optional[str], now: float) -> tuple[int, str]:
        """The bench override: one OPEN on a disarmed, landed aircraft.

        ``context_problem``: why the integrator's bench interlock forbids it
        (``bench_interlock.BenchInterlock.problem``), or None."""
        if not self.ready():
            message = "bench OPEN not sent: " + self._not_ready_reason()
            self._error(f"Charger/gripper: {message}.")
            return RESPONSE_ERROR, message
        problem = self.px4.disarmed_and_landed_problem(now)
        if problem is None and self.cable_latch_in_flight:
            problem = ("the gripper latched while the aircraft was armed (a cable landing) and the "
                       "aircraft has not been disarmed on the ground with the gripper OPEN since")
        if problem is None:
            problem = context_problem
        if problem:
            return self._refuse(f"bench OPEN refused: {problem}", now)
        self.bench_until = now + BENCH_OPEN_WINDOW_S
        self._error("Charger/gripper: BENCH OVERRIDE: OPEN commanded on a disarmed, landed aircraft.")
        return self._accept_open("bench", now)

    def _accept_open(self, source: str, now: float, *, override: bool = False) -> tuple[int, str]:
        board_open = self.board_fresh_status(now) == GRIPPER_STATUS_OPEN
        self._set_command(COMMAND_OPEN, source, now)
        if override:
            self.open_override = True
        self.open_requested_at = None if board_open else now
        self.open_verification_failed = False
        if not self._send(COMMAND_OPEN, now):
            return RESPONSE_ERROR, "OPEN could not be written to the board (link lost)"
        self._info(f"Charger/gripper: OPEN sent ({source}{', board already OPEN' if board_open else ''}).")
        return RESPONSE_SUCCESS, ""

    def _refuse(self, reason: str, now: float) -> tuple[int, str]:
        self.last_refusal_reason = reason
        self.dirty = True
        self._error(f"Charger/gripper: {reason}.")
        return RESPONSE_REFUSED, reason

    def _withdraw_open(self, problem: str, now: float) -> None:
        # Never an operator override (board_frame and tick skip it).
        reason = f"OPEN withdrawn before the board reported OPEN: {problem}"
        self.last_refusal_reason = reason
        self.open_requested_at = None
        self.bench_until = None
        self._set_command(COMMAND_CLOSE, "withdrawn", now)
        self._error(f"Charger/gripper: {reason}. Commanding CLOSE.")

    def _not_ready_reason(self) -> str:
        if self.link_problem:
            return self.link_problem
        if not self.link_up:
            return "the charger/gripper link is down"
        return "no status frame from the board since the link (re)opened"

    def _set_command(self, command: int, source: str, now: float) -> None:
        if command != self.command or source != self.command_source:
            self.dirty = True
        if command != self.command:
            self.last_command_time = now
        if command != COMMAND_OPEN:
            # Only a CLOSE ends an operator's OPEN.
            self.open_override = False
        self.command = command
        self.command_source = source

    def _send(self, command: int, now: float) -> bool:
        try:
            self._write("open" if command == COMMAND_OPEN else "close")
            return True
        except Exception as exc:  # serial/GPIO error: stay alive, stop writing
            self.link_lost(f"write failed: {exc}", now)
            return False

    # ----------------------------------------------------------------- tick
    def tick(self, now: float) -> None:
        """Periodic resend of the commanded state (the board's command period)."""
        if not self.ready() or self.command == COMMAND_UNKNOWN:
            return
        if self.feedback and self.command == COMMAND_OPEN and self.board_fresh_status(now) != GRIPPER_STATUS_OPEN:
            problem = None if self.open_override else self.open_gate_problem(now, include_bench=True)
            if problem:
                self._withdraw_open(problem, now)
            elif (self.open_requested_at is not None and not self.open_verification_failed
                  and now - self.open_requested_at > OPEN_CONFIRM_TIMEOUT_S):
                self.open_verification_failed = True
                self.last_refusal_reason = (
                    f"OPEN not confirmed: the board did not report OPEN within {OPEN_CONFIRM_TIMEOUT_S:.1f} s "
                    f"of the OPEN command ({self._board_description(now)})"
                )
                self.dirty = True
                self._error(
                    f"Charger/gripper: {self.last_refusal_reason}; still commanding OPEN "
                    + ("(operator override)." if self.open_override
                       else "while PX4 reports flight with upward thrust.")
                )
        if self.bench_until is not None and now > self.bench_until:
            self.bench_until = None
        self._send(self.command, now)

    # ---------------------------------------------------------------- state
    def state(self, now: float) -> CommandedState:
        fresh = self.board_fresh_status(now)
        age = _age(now, self.last_frame_time)
        return CommandedState(
            command=self.command,
            command_source=self.command_source,
            last_command_time=self.last_command_time,
            board_status=BOARD_STATUS_UNKNOWN if fresh is None else int(fresh),
            board_frame_age_s=-1.0 if age is None else float(age),
            last_refusal_reason=self.last_refusal_reason,
            open_pending=self.open_requested_at is not None,
            open_verification_failed=self.open_verification_failed,
        )

    def take_dirty(self) -> bool:
        dirty = self.dirty
        self.dirty = False
        return dirty

