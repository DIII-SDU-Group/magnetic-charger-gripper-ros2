"""Writing the board's runtime parameters (protocol 2.1, no ROS).

The board keeps its parameters in RAM: at every power-on the firmware
defaults are back and the status frames' flag "defaults in effect" is set.
``BoardParameterSync`` keeps the board on the driver's desired values:

- a sync sets every parameter, one command frame at a time, each checked by
  its ack (op, id and the value now in force), with bounded retries per frame
  (no ack within ``ack_timeout_s``, a bad-checksum or malformed ack);
- the two thresholds are written in an order that keeps LOW <= HIGH true at
  every step (the board refuses a set that would break it);
- a sync is due when the node starts, when a status frame shows "defaults in
  effect", when the board restarted (its frame counter restarted), and when
  the desired values change;
- a failed sync (no ack after the retries, a value refused) reads the values
  in force back (get), reports them and a degraded state, and is retried with
  an exponential backoff;
- command frames are sent only when ``may_send`` allows it (the driver: the
  link is up with a fresh status frame, in any gripper state: in protocol 2.1
  no frame, nor any part of one, is an open or close command).

Open and close never wait for any of this: the sync only queues frames for
the driver's single serial writer.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Callable, Dict, List, Optional

from magnetic_charger_gripper.protocol import (
    ACK_BAD_CHECKSUM,
    ACK_MALFORMED,
    ACK_OK,
    CHARGER_POWER_THRES,
    OP_GET,
    OP_SET,
    PARAMETERS,
    THRESHOLD_HIGH,
    THRESHOLD_LOW,
    Ack,
    StatusFrame,
    encode_command,
    parameter_problem,
)

STATE_UNKNOWN = "unknown"
STATE_SYNCING = "syncing"
STATE_IN_SYNC = "in_sync"
STATE_DEFERRED = "deferred"
STATE_DEGRADED = "degraded"

# The board acks at once from its main loop; it drops a partial frame after
# 100 ms (with a malformed ack). A frame is retried after this long.
ACK_TIMEOUT_S = 0.4
ATTEMPTS_PER_FRAME = 3
# A frame is resent no sooner than this after its previous attempt (the board
# discards a partial frame after 100 ms).
RETRY_DELAY_S = 0.15
BACKOFF_INITIAL_S = 2.0
BACKOFF_MAX_S = 60.0
# A sync triggered by "defaults in effect" waits at least this long after the
# previous sync ended (the flag of a frame already in flight may still be set).
RESYNC_MIN_INTERVAL_S = 2.0

Logger = Callable[[str], None]


def _noop(_: str) -> None:
    pass


@dataclass
class _Operation:
    op: int
    id: int
    value: int = 0
    attempts: int = 0
    sent_at: Optional[float] = None
    not_before: float = 0.0


def threshold_order(current_high: int, current_low: int, high: int, low: int) -> List[int]:
    """The order (parameter ids) in which to set HIGH and LOW so that
    LOW <= HIGH holds after each step, starting from the values in force."""
    if current_low <= high:
        return [THRESHOLD_HIGH.id, THRESHOLD_LOW.id]  # HIGH first keeps LOW <= HIGH
    # The current LOW is above the new HIGH: lower LOW first (low <= high < current_low <= current_high).
    return [THRESHOLD_LOW.id, THRESHOLD_HIGH.id]


class BoardParameterSync:
    def __init__(
        self,
        send: Callable[[bytes], bool],
        *,
        desired: Optional[Callable[[], Dict[int, int]]] = None,
        may_send: Callable[[float], Optional[str]] = lambda _now: None,
        info: Logger = _noop,
        warn: Logger = _noop,
        error: Logger = _noop,
    ) -> None:
        self._send = send
        self._may_send = may_send
        self._info, self._warn, self._error = info, warn, error
        # The desired values: read from ``desired`` at each use (the driver's
        # ROS parameters), else the values given to set_desired.
        self._desired_provider = desired
        self._desired_values: Optional[Dict[int, int]] = None
        # The values in force on the board, from acks (None: not known).
        self.effective: Dict[int, Optional[int]] = {pid: None for pid in PARAMETERS}
        self.state = STATE_UNKNOWN
        self.message = "no parameters written yet"
        self.defaults_in_effect: Optional[bool] = None
        self.syncs_completed = 0
        self.syncs_failed = 0
        self.frames_sent = 0
        self.acks_matched = 0
        self.acks_unsolicited = 0
        self.acks_malformed = 0
        self._phase: Optional[str] = None  # None, "read", "write" or "readback"
        self._queue: List[_Operation] = []
        self._in_flight: Optional[_Operation] = None
        self._failures: List[str] = []
        self._due = False
        self._due_reason = ""
        self._retry_at: Optional[float] = None
        self._backoff_s = BACKOFF_INITIAL_S
        self._last_sync_end: Optional[float] = None
        self.dirty = True

    # -------------------------------------------------------------- inputs
    @property
    def desired(self) -> Optional[Dict[int, int]]:
        """The values to keep on the board, or None while none are valid."""
        values = self._desired_provider() if self._desired_provider is not None else self._desired_values
        if values is None or parameter_problem(values):
            return None
        return {pid: int(values[pid]) for pid in PARAMETERS}

    def set_desired(self, values: Dict[int, int]) -> Optional[str]:
        """The values to keep on the board (without a provider); returns why
        they are refused, or None (then a sync is due if they changed)."""
        problem = parameter_problem(values)
        if problem:
            return problem
        values = {pid: int(values[pid]) for pid in PARAMETERS}
        if values != self._desired_values:
            self._desired_values = values
            self.request_sync("the desired parameter values changed")
        return None

    def desired_changed(self) -> Optional[str]:
        """The provider's values changed: why they are refused, or None (a
        sync is due)."""
        values = self._desired_provider() if self._desired_provider is not None else self._desired_values
        problem = parameter_problem(values or {})
        if problem:
            return problem
        self.request_sync("the desired parameter values changed")
        return None

    def request_sync(self, reason: str) -> None:
        """A sync is due (at once, whatever the backoff)."""
        if not self._due:
            self._due_reason = reason
        self._due = True
        self._retry_at = None
        self._backoff_s = BACKOFF_INITIAL_S
        self.dirty = True

    def link_lost(self) -> None:
        """The serial link closed: nothing is in flight any more, and the board
        may restart meanwhile; the next frame decides."""
        if self._phase is not None:
            self._phase = None
            self._queue.clear()
            self._in_flight = None
            self._failures.clear()
            self._due = True
            self._due_reason = "the link was lost during a sync"
        self.effective = {pid: None for pid in PARAMETERS}
        self.dirty = True

    def on_status(self, frame: StatusFrame, now: float, *, board_restarted: bool = False) -> None:
        if self.defaults_in_effect != frame.defaults_in_effect:
            self.defaults_in_effect = frame.defaults_in_effect
            self.dirty = True
        if board_restarted:
            # RAM parameters are lost; whatever is in flight is void.
            self.effective = {pid: None for pid in PARAMETERS}
            self._abort()
            self.request_sync("the board restarted (frame counter restart)")
            return
        if frame.defaults_in_effect and self._phase is None and not self._due:
            recent = self._last_sync_end is not None and now - self._last_sync_end < RESYNC_MIN_INTERVAL_S
            if not recent:
                self.effective = {pid: None for pid in PARAMETERS}
                self.request_sync("the board reports its defaults in effect")

    def on_ack(self, ack: Ack, now: float) -> None:
        operation = self._in_flight
        if ack.status == ACK_MALFORMED:
            self.acks_malformed += 1
        if operation is None or ack.op != operation.op or ack.id != operation.id:
            # Unsolicited: the board's malformed ack about 100 ms after a
            # partial frame, or a late ack of an operation already retried.
            self.acks_unsolicited += 1
            if ack.id in PARAMETERS and ack.op in (OP_SET, OP_GET):
                self.effective[ack.id] = ack.value  # always the value in force
            self.dirty = True
            return
        self.acks_matched += 1
        self._in_flight = None
        if ack.id in PARAMETERS:
            self.effective[ack.id] = ack.value
        self.dirty = True
        spec = PARAMETERS.get(ack.id)
        name = spec.name if spec else f"id {ack.id}"
        if ack.status in (ACK_BAD_CHECKSUM, ACK_MALFORMED):
            self._retry(operation, f"{name}: the board answered '{ack.status_name}'", now)
            return
        if ack.status != ACK_OK:
            refused = f"{operation.value}" if operation.op == OP_SET else "get"
            self._failures.append(f"{name}: the board refused {refused} ({ack.status_name}); {ack.value} is in force")
            self._drop_dependent(operation)
            return
        if operation.op == OP_SET and ack.value != operation.value:
            self._failures.append(f"{name}: set {operation.value}, but the board reports {ack.value}")

    # ---------------------------------------------------------------- tick
    def tick(self, now: float) -> None:
        if self._in_flight is not None:
            sent_at = self._in_flight.sent_at
            if sent_at is not None and now - sent_at <= ACK_TIMEOUT_S:
                return
            operation, self._in_flight = self._in_flight, None
            spec = PARAMETERS.get(operation.id)
            self._retry(operation, f"{spec.name if spec else operation.id}: no ack within {ACK_TIMEOUT_S:.1f} s", now)
        if self._phase is None:
            if not self._due or self.desired is None:
                return
            if self._retry_at is not None and now < self._retry_at:
                return
        if not self._queue and self._phase is not None:
            self._advance(now)
        if self._phase is None and self._due and self.desired is not None and (
                self._retry_at is None or now >= self._retry_at):
            reason = self._may_send(now)
            if reason:
                self._set_state(STATE_DEFERRED, f"parameter writes deferred: {reason}")
                return
            self._start()
        if not self._queue:
            return
        reason = self._may_send(now)
        if reason:
            self._set_state(STATE_DEFERRED, f"parameter writes deferred: {reason}")
            return
        if self._queue[0].not_before > now:
            return
        if self.state == STATE_DEFERRED:
            self._set_state(STATE_SYNCING, f"writing the board's parameters ({self._due_reason})")
        operation = self._queue.pop(0)
        operation.attempts += 1
        operation.sent_at = now
        frame = encode_command(operation.op, operation.id, operation.value if operation.op == OP_SET else 0)
        if self._send(frame):
            self.frames_sent += 1
            self._in_flight = operation
        else:
            self._retry(operation, "the frame could not be written (link down)", now)

    # ------------------------------------------------------------- helpers
    def _start(self) -> None:
        self._due = False
        self._failures.clear()
        high = self.effective.get(THRESHOLD_HIGH.id)
        low = self.effective.get(THRESHOLD_LOW.id)
        if high is None or low is None:
            # The order of the threshold writes depends on the values in force.
            self._phase = "read"
            self._queue = [_Operation(OP_GET, THRESHOLD_HIGH.id), _Operation(OP_GET, THRESHOLD_LOW.id)]
        else:
            self._phase = "write"
            self._queue = self._set_operations(high, low)
        self._set_state(STATE_SYNCING, f"writing the board's parameters ({self._due_reason})")
        self._info(f"Charger/gripper: writing the board's parameters ({self._due_reason}).")

    def _set_operations(self, high: int, low: int) -> List[_Operation]:
        desired = self.desired or {}
        order = threshold_order(high, low, desired[THRESHOLD_HIGH.id], desired[THRESHOLD_LOW.id])
        return [_Operation(OP_SET, pid, desired[pid]) for pid in order] + [
            _Operation(OP_SET, CHARGER_POWER_THRES.id, desired[CHARGER_POWER_THRES.id])]

    def _advance(self, now: float) -> None:
        if self._phase == "read":
            high = self.effective.get(THRESHOLD_HIGH.id)
            low = self.effective.get(THRESHOLD_LOW.id)
            if not self._failures and high is not None and low is not None:
                self._phase = "write"
                self._queue = self._set_operations(high, low)
                return
            self._failures.append("the thresholds in force could not be read")
        if self._phase == "write":
            mismatched = [PARAMETERS[pid].name for pid in PARAMETERS
                          if self.effective.get(pid) != (self.desired or {}).get(pid)]
            if not self._failures and not mismatched:
                self._succeed(now)
                return
            if not self._failures:
                self._failures.append(f"{', '.join(mismatched)} differ from the desired values")
            unknown = [pid for pid in PARAMETERS if self.effective.get(pid) is None]
            if unknown:
                # Report what is in force: read back what no ack told.
                self._phase = "readback"
                self._queue = [_Operation(OP_GET, pid) for pid in unknown]
                return
        self._fail(now)

    def _succeed(self, now: float) -> None:
        self._phase = None
        self.syncs_completed += 1
        self._backoff_s = BACKOFF_INITIAL_S
        self._retry_at = None
        self._last_sync_end = now
        self._set_state(STATE_IN_SYNC, "the board's parameters match the desired values")
        self._info("Charger/gripper: the board's parameters are written and acknowledged.")

    def _fail(self, now: float) -> None:
        self._phase = None
        self.syncs_failed += 1
        self._last_sync_end = now
        self._retry_at = now + self._backoff_s
        message = (f"parameter write failed: {'; '.join(self._failures)}; in force: "
                   f"{self.effective_description()}; retrying in {self._backoff_s:.0f} s")
        self._backoff_s = min(BACKOFF_MAX_S, self._backoff_s * 2.0)
        self._due = True
        self._failures.clear()
        self._set_state(STATE_DEGRADED, message)
        self._error(f"Charger/gripper: {message}.")

    def _abort(self) -> None:
        self._phase = None
        self._queue.clear()
        self._in_flight = None
        self._failures.clear()

    def _retry(self, operation: _Operation, reason: str, now: float) -> None:
        if operation.attempts < ATTEMPTS_PER_FRAME:
            operation.not_before = now + RETRY_DELAY_S
            self._warn(f"Charger/gripper: {reason}; retrying ({operation.attempts}/{ATTEMPTS_PER_FRAME}).")
            self._queue.insert(0, operation)
        else:
            self._failures.append(f"{reason} after {operation.attempts} attempts")
            self._drop_dependent(operation)
        self.dirty = True

    def _drop_dependent(self, operation: _Operation) -> None:
        """A threshold set failed: the other threshold's set was ordered on it
        (LOW <= HIGH), so it is not sent either; the power threshold is."""
        if operation.op == OP_SET and operation.id in (THRESHOLD_HIGH.id, THRESHOLD_LOW.id):
            self._queue = [op for op in self._queue
                           if not (op.op == OP_SET and op.id in (THRESHOLD_HIGH.id, THRESHOLD_LOW.id))]

    def effective_description(self) -> str:
        return ", ".join(
            f"{PARAMETERS[pid].name}={'unknown' if self.effective.get(pid) is None else self.effective[pid]}"
            for pid in PARAMETERS)

    def take_dirty(self) -> bool:
        dirty, self.dirty = self.dirty, False
        return dirty

    def _set_state(self, state: str, message: str) -> None:
        if state != self.state or message != self.message:
            self.state = state
            self.message = message
            self.dirty = True
