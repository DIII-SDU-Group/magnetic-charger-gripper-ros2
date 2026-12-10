"""The bench override's interlock: the integrator's own reasons to refuse it.

The driver refuses a bench OPEN unless PX4 reports the aircraft disarmed and
landed and no latch while armed (a cable landing) has been seen since the last
ground disarm with the gripper OPEN. An integrating stack usually knows more,
for example that its state estimate puts the aircraft on a power line or that
a cable mission is running. It adds those checks as a bench interlock: a class
named by the driver's ``bench_interlock`` parameter as ``"module:Class"``,
importable in the driver's process, created when the driver configures and
destroyed when it cleans up or shuts down::

    class MyInterlock(BenchInterlock):
        def __init__(self, node):
            super().__init__(node)
            self._sub = node.create_subscription(...)

        def problem(self, now):
            return None if ... else "why the bench OPEN is refused"

        def expected_latch(self, now):  # optional
            return "a cable landing is in progress" if ... else None

The same knowledge also says when a latch while PX4 reports the aircraft
armed is expected (a cable landing): ``expected_latch(now)`` returns why, and
the driver then logs that latch as information instead of a warning.

An empty ``bench_interlock`` adds no checks. A class that cannot be loaded
fails the configure transition: the driver never runs without the interlock
it was configured with.
"""

from __future__ import annotations

import importlib
from typing import Optional


class BenchInterlock:
    """Base class of a bench interlock.

    ``node`` is the driver's lifecycle node: create subscriptions on it.
    ``problem(now)`` is asked on every bench OPEN request, ``now`` being
    ``time.monotonic()`` seconds; it returns why the bench OPEN must be
    refused, or None.
    """

    def __init__(self, node) -> None:
        self.node = node

    def problem(self, now: float) -> Optional[str]:
        return None

    def expected_latch(self, now: float) -> Optional[str]:
        """Why a latch while PX4 reports the aircraft armed is expected now
        (a cable landing in progress), or None: then it is unexpected and
        logged as a warning. ``now`` as for ``problem``."""
        return None

    def destroy(self) -> None:
        """Release what the interlock created on the node (the default
        destroys every subscription listed in ``self.subscriptions``)."""
        for subscription in getattr(self, "subscriptions", ()):
            try:
                self.node.destroy_subscription(subscription)
            except Exception:  # silent: teardown, best effort
                pass


def load_bench_interlock(spec: str, node) -> Optional[BenchInterlock]:
    """The interlock named by ``spec`` ("module:Class"), or None for ""."""
    spec = (spec or "").strip()
    if not spec:
        return None
    module_name, separator, class_name = spec.partition(":")
    if not separator or not module_name or not class_name:
        raise ValueError(f"bench_interlock must be 'module:Class', not {spec!r}")
    cls = getattr(importlib.import_module(module_name), class_name)
    interlock = cls(node)
    if not callable(getattr(interlock, "problem", None)):
        raise TypeError(f"bench_interlock {spec!r} has no problem(now) method")
    return interlock
