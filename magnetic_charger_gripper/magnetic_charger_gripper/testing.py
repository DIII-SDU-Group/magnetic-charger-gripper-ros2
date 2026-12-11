"""A fake board on a pseudo-terminal, for tests of the driver and of stacks
that integrate it.

The driver opens ``FakeBoard.slave_path`` (or a symlink to it) as its serial
port. The fake behaves as PROTOCOL.md describes a protocol 2.1 board:

- while ``gripper_status`` is not None it sends a 15-byte status frame every
  ``period_s`` with an incrementing counter and the "defaults in effect" flag
  until a parameter is set;
- it reads the driver's bytes as the firmware does: a 0xFB starts a 7-byte
  command frame (any byte is data inside it; a wrong end byte or 100 ms
  without a byte ends it with a "malformed" ack, and a wrong end byte is then
  read as if outside a frame), and outside a frame ``A5 5A`` (the second
  byte within 100 ms) is OPEN and ``C3 3C`` is CLOSE; single bytes are never
  commands;
- it applies set/get with the firmware's ranges and LOW <= HIGH and answers
  every command frame with an ack.

The commands it read are recorded as codes, ``OPEN_CODE`` (0x00) and
``CLOSE_CODE`` (0x01) (``bytes_since``).

Knobs for tests: ``drop_acks`` (answer nothing), ``corrupt_next_acks``
(bad checksums), ``restart()`` (counter and parameters back to power-on),
``protocol=PROTOCOL_VERSION_2_0`` (a firmware 2.0 board: version byte 0x02,
single-byte commands 0x00/'o' open and 0x01 close), ``protocol=1`` (a v1
board: 9-byte frames, single-byte commands, no parameter frames) and
``on_received`` (called with each received byte).
"""

from __future__ import annotations

import ctypes
import os
import pty
import signal
import subprocess
import select
import threading
import time

from magnetic_charger_gripper.protocol import (
    ACK_BAD_CHECKSUM,
    ACK_MALFORMED,
    ACK_OK,
    ACK_OUT_OF_RANGE,
    ACK_UNKNOWN,
    CLOSE_COMMAND,
    CMD_END,
    CMD_FRAME_LEN,
    CMD_START,
    FLAG_DEFAULTS_IN_EFFECT,
    FLAG_PO_HIGH,
    OP_GET,
    OP_SET,
    OPEN_COMMAND,
    PARAMETERS,
    PROTOCOL_VERSION,
    PROTOCOL_VERSION_2_0,
    THRESHOLD_HIGH,
    THRESHOLD_LOW,
    StatusFrame,
    encode_ack,
    encode_status,
    xor_checksum,
)


_PR_SET_PDEATHSIG = 1


def _die_with_parent() -> None:  # runs in the child, before exec
    os.setsid()  # a process group of its own: the harness kills it whole
    try:
        ctypes.CDLL("libc.so.6", use_errno=True).prctl(_PR_SET_PDEATHSIG, signal.SIGKILL)
    except OSError:
        pass
    if os.getppid() == 1:  # the test died before prctl
        os._exit(1)


def spawn_test_process(args, **kwargs) -> subprocess.Popen:
    """A node or board started by a test that cannot outlive the test.

    The child gets a process group of its own (``kill_test_process`` ends the
    whole group) and is killed by the kernel when the test process dies
    (Linux ``PR_SET_PDEATHSIG``), also when a timeout SIGKILLs the test and
    no teardown runs: a leftover driver stays in the ROS graph and breaks the
    next run's tests ("still in the graph 30 s after it ended")."""
    return subprocess.Popen(args, preexec_fn=_die_with_parent, **kwargs)


def kill_test_process(process: subprocess.Popen | None, sig: int = signal.SIGKILL,
                      timeout: float = 10.0) -> None:
    """Ends a ``spawn_test_process`` child and everything in its group."""
    if process is None or process.poll() is not None:
        return  # exited and reaped: its pid may be reused, never signal it
    try:
        os.killpg(process.pid, sig)
    except (ProcessLookupError, PermissionError):
        pass
    try:
        process.wait(timeout=timeout)
    except subprocess.TimeoutExpired:
        try:
            os.killpg(process.pid, signal.SIGKILL)
        except (ProcessLookupError, PermissionError):
            pass
        process.wait(timeout=timeout)

COMMAND_FRAME_TIMEOUT_S = 0.1
COMMAND_PAIR_TIMEOUT_S = 0.1

# The commands the fake board read, as recorded in ``FakeBoard.commands``.
OPEN_CODE = 0x00
CLOSE_CODE = 0x01
# Protocol 2.0 and v1 boards: single command bytes.
_SINGLE_BYTE_COMMANDS = {0x00: OPEN_CODE, ord("o"): OPEN_CODE, 0x01: CLOSE_CODE}
_PAIRS = {(OPEN_COMMAND[0], OPEN_COMMAND[1]): OPEN_CODE, (CLOSE_COMMAND[0], CLOSE_COMMAND[1]): CLOSE_CODE}
_PAIR_FIRST = {OPEN_COMMAND[0], CLOSE_COMMAND[0]}


class FakeBoardParameters:
    """The firmware's parameter rules (PROTOCOL.md)."""

    def __init__(self) -> None:
        self.values = {pid: spec.default for pid, spec in PARAMETERS.items()}
        self.defaults_in_effect = True

    def set(self, parameter_id: int, value: int) -> int:
        spec = PARAMETERS.get(parameter_id)
        if spec is None:
            return ACK_UNKNOWN
        if not spec.minimum <= value <= spec.maximum:
            return ACK_OUT_OF_RANGE
        if parameter_id == THRESHOLD_HIGH.id and self.values[THRESHOLD_LOW.id] > value:
            return ACK_OUT_OF_RANGE
        if parameter_id == THRESHOLD_LOW.id and value > self.values[THRESHOLD_HIGH.id]:
            return ACK_OUT_OF_RANGE
        self.values[parameter_id] = value
        self.defaults_in_effect = False
        return ACK_OK


class FakeBoard:
    """The board side of a pseudo-terminal."""

    def __init__(self, period_s: float = 1.0, protocol: int = PROTOCOL_VERSION):
        self.master, slave = pty.openpty()
        self.slave_path = os.ttyname(slave)
        os.close(slave)  # the driver opens it by path
        os.set_blocking(self.master, False)
        self.protocol = protocol
        self.received: list[tuple[float, int]] = []   # every byte
        self.commands: list[tuple[float, int]] = []   # OPEN_CODE / CLOSE_CODE, as the board reads them
        self.frames: list[tuple[float, bytes]] = []   # complete command frames
        self.acks_sent: list[bytes] = []
        self.gripper_status: int | None = None  # None: silent
        self.charger_status = 0
        self.operating_mode = 0
        self.battery_voltage_raw = 0x0900  # 1/100 V
        self.charging_power_raw = 0  # 1/10 W
        self.sensed_current_raw = 2048
        self.po_phase_high = False
        self.counter = 0
        self.parameters = FakeBoardParameters()
        self.drop_acks = False
        self.corrupt_next_acks = 0
        self.period_s = period_s
        # Called with each byte the driver writes, from the reader thread, as
        # it arrives (for tests that react to a command at once).
        self.on_received = None
        self.closed = False
        self._frame = bytearray()
        self._frame_time = 0.0
        self._pending: int | None = None  # a pair's first byte
        self._pending_time = 0.0
        self._lock = threading.Lock()
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    # ------------------------------------------------------------- frames
    def frame(self, gripper: int) -> bytes:
        if self.protocol == 1:
            return bytes([
                0xFA,
                (self.battery_voltage_raw >> 8) & 0xFF, self.battery_voltage_raw & 0xFF,
                (self.charging_power_raw >> 8) & 0xFF, self.charging_power_raw & 0xFF,
                self.charger_status, self.operating_mode, gripper, 0xFC,
            ])
        flags = (FLAG_PO_HIGH if self.po_phase_high else 0) | (
            FLAG_DEFAULTS_IN_EFFECT if self.parameters.defaults_in_effect else 0)
        data = encode_status(StatusFrame(
            counter=self.counter, battery_voltage_x100=self.battery_voltage_raw,
            charging_power_x10=self.charging_power_raw, charger_status=self.charger_status,
            operating_mode=self.operating_mode, gripper_status=gripper,
            sensed_current_raw=self.sensed_current_raw, flags=flags),
            version=self.protocol)
        self.counter = (self.counter + 1) & 0xFF
        return data

    def restart(self) -> None:
        """A power cycle: the counter restarts at 0 and the defaults are back."""
        with self._lock:
            self.counter = 0
            self.parameters = FakeBoardParameters()
            self._frame.clear()
            self._pending = None

    # ------------------------------------------------------------ the line
    def _run(self):
        next_frame = time.monotonic()
        while not self.closed:
            try:
                ready, _, _ = select.select([self.master], [], [], 0.02)
                if ready:
                    data = os.read(self.master, 1024)
                    now = time.monotonic()
                    with self._lock:
                        for byte in data:
                            self.received.append((now, byte))
                            self._receive(byte, now)
                    if self.on_received is not None:
                        for byte in data:
                            self.on_received(byte)
            except OSError:
                pass  # the driver has not opened the slave yet (EIO)
            now = time.monotonic()
            with self._lock:
                if self._frame and now - self._frame_time > COMMAND_FRAME_TIMEOUT_S:
                    self._ack_partial(ACK_MALFORMED)
            if self.gripper_status is not None and now >= next_frame:
                try:
                    os.write(self.master, self.frame(self.gripper_status))
                except OSError:
                    pass
                next_frame = time.monotonic() + self.period_s

    def _receive(self, byte: int, now: float) -> None:
        if self.protocol == 1:
            if byte in _SINGLE_BYTE_COMMANDS:
                self.commands.append((now, _SINGLE_BYTE_COMMANDS[byte]))
            return
        if self._frame:
            self._frame_time = now
            if len(self._frame) < CMD_FRAME_LEN - 1:
                self._frame.append(byte)
                return
            if byte != CMD_END:
                self._ack_partial(ACK_MALFORMED)
                if self.protocol == PROTOCOL_VERSION_2_0:
                    if byte == CMD_START:
                        self._frame.append(byte)
                    return
                self._idle(byte, now)  # the frame lost a byte: this one was sent next
                return
            self._frame.append(byte)
            self._finish_frame(now)
            return
        if self.protocol == PROTOCOL_VERSION_2_0:
            if byte == CMD_START:
                self._frame.append(byte)
                self._frame_time = now
            elif byte in _SINGLE_BYTE_COMMANDS:
                self.commands.append((now, _SINGLE_BYTE_COMMANDS[byte]))
            return
        self._idle(byte, now)

    def _idle(self, byte: int, now: float) -> None:
        """A byte outside a frame (protocol 2.1)."""
        if self._pending is not None:
            first, self._pending = self._pending, None
            code = _PAIRS.get((first, byte))
            if code is not None and now - self._pending_time <= COMMAND_PAIR_TIMEOUT_S:
                self.commands.append((now, code))
                return
        if byte == CMD_START:
            self._frame.append(byte)
            self._frame_time = now
        elif byte in _PAIR_FIRST:
            self._pending, self._pending_time = byte, now

    def _finish_frame(self, now: float) -> None:
        frame = bytes(self._frame)
        self._frame.clear()
        self.frames.append((now, frame))
        op, parameter_id = frame[1], frame[2]
        value = (frame[3] << 8) | frame[4]
        value = value - 0x10000 if value & 0x8000 else value
        if xor_checksum(frame[1:5]) != frame[5]:
            status = ACK_BAD_CHECKSUM
        elif op not in (OP_SET, OP_GET) or parameter_id not in PARAMETERS:
            status = ACK_UNKNOWN
        elif op == OP_SET:
            status = self.parameters.set(parameter_id, value)
        else:
            status = ACK_OK
        self._send_ack(op, parameter_id, status)

    def _ack_partial(self, status: int) -> None:
        op = self._frame[1] if len(self._frame) > 1 else 0
        parameter_id = self._frame[2] if len(self._frame) > 2 else 0
        self._frame.clear()
        self._send_ack(op, parameter_id, status)

    def _send_ack(self, op: int, parameter_id: int, status: int) -> None:
        ack = encode_ack(op, parameter_id, self.parameters.values.get(parameter_id, 0), status)
        if self.drop_acks:
            return
        if self.corrupt_next_acks > 0:
            self.corrupt_next_acks -= 1
            ack = ack[:6] + bytes([ack[6] ^ 0xFF]) + ack[7:]
        self.acks_sent.append(ack)
        try:
            os.write(self.master, ack)
        except OSError:
            pass

    # ----------------------------------------------------------- queries
    def send_now(self, gripper: int):
        os.write(self.master, self.frame(gripper))

    def send_raw(self, data: bytes):
        os.write(self.master, data)

    def bytes_since(self, since: float = 0.0) -> list[int]:
        """The commands the board read, as codes: OPEN_CODE (0x00) and
        CLOSE_CODE (0x01). On the wire they are the two-byte commands (a
        protocol 2.0 or v1 board: the single bytes); ``raw_since`` has the
        bytes."""
        with self._lock:
            return [byte for when, byte in self.commands if when >= since]

    def raw_since(self, since: float = 0.0) -> list[int]:
        """Every byte the driver wrote, frames included."""
        with self._lock:
            return [byte for when, byte in self.received if when >= since]

    def frames_since(self, since: float = 0.0) -> list[bytes]:
        with self._lock:
            return [frame for when, frame in self.frames if when >= since]

    def close(self):
        self.closed = True
        self._thread.join(timeout=2.0)
        try:
            os.close(self.master)
        except OSError:
            pass
