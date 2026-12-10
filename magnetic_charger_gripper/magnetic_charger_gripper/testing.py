"""A fake board on a pseudo-terminal, for tests of the driver and of stacks
that integrate it.

The driver opens ``FakeBoard.slave_path`` (or a symlink to it) as its serial
port. The fake records every byte the driver writes and, while
``gripper_status`` is not None, sends a status frame every ``period_s``
(PROTOCOL.md: 0xFA, battery, power, charger status, operating mode, gripper,
0xFC).
"""

from __future__ import annotations

import os
import pty
import select
import threading
import time


class FakeBoard:
    """The board side of a pseudo-terminal: records bytes, sends status frames."""

    def __init__(self, period_s: float = 1.0):
        self.master, slave = pty.openpty()
        self.slave_path = os.ttyname(slave)
        os.close(slave)  # the driver opens it by path
        os.set_blocking(self.master, False)
        self.received: list[tuple[float, int]] = []
        self.gripper_status: int | None = None  # None: silent
        self.charger_status = 0
        self.operating_mode = 0
        self.battery_voltage_raw = 0x0900  # 1/100 V
        self.charging_power_raw = 0  # 1/10 W
        self.period_s = period_s
        # Called with each byte the driver writes, from the reader thread, as
        # it arrives (for tests that react to a command at once).
        self.on_received = None
        self.closed = False
        self._lock = threading.Lock()
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def frame(self, gripper: int) -> bytes:
        return bytes([
            0xFA,
            (self.battery_voltage_raw >> 8) & 0xFF, self.battery_voltage_raw & 0xFF,
            (self.charging_power_raw >> 8) & 0xFF, self.charging_power_raw & 0xFF,
            self.charger_status, self.operating_mode, gripper, 0xFC,
        ])

    def _run(self):
        next_frame = time.monotonic()
        while not self.closed:
            try:
                ready, _, _ = select.select([self.master], [], [], 0.02)
                if ready:
                    data = os.read(self.master, 1024)
                    now = time.monotonic()
                    with self._lock:
                        self.received.extend((now, byte) for byte in data)
                    if self.on_received is not None:
                        for byte in data:
                            self.on_received(byte)
            except OSError:
                pass  # the driver has not opened the slave yet (EIO)
            if self.gripper_status is not None and time.monotonic() >= next_frame:
                try:
                    os.write(self.master, self.frame(self.gripper_status))
                except OSError:
                    pass
                next_frame = time.monotonic() + self.period_s

    def send_now(self, gripper: int):
        os.write(self.master, self.frame(gripper))

    def bytes_since(self, since: float = 0.0) -> list[int]:
        with self._lock:
            return [byte for when, byte in self.received if when >= since]

    def close(self):
        self.closed = True
        self._thread.join(timeout=2.0)
        try:
            os.close(self.master)
        except OSError:
            pass
