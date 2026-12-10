"""Test children cannot outlive the test (testing.spawn_test_process): a
leftover driver stays in the ROS graph and breaks later runs."""

import os
import signal
import subprocess
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from magnetic_charger_gripper.testing import kill_test_process, spawn_test_process  # noqa: E402

PACKAGE = Path(__file__).resolve().parents[1]


def _alive(pid: int) -> bool:
    try:
        os.kill(pid, 0)
    except ProcessLookupError:
        return False
    # A zombie is gone for every purpose here. The process can be reaped between the kill(0) and
    # the read (ESRCH, ProcessLookupError) or before the open (ENOENT); its name, in parentheses,
    # may hold spaces, so the state is the first field after the last ")".
    try:
        return Path(f"/proc/{pid}/stat").read_text().rsplit(")", 1)[1].split()[0] != "Z"
    except (OSError, IndexError):
        return False


def _wait_gone(pid: int, timeout: float = 5.0) -> bool:
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if not _alive(pid):
            return True
        time.sleep(0.05)
    return not _alive(pid)


def test_a_child_dies_with_a_sigkilled_test_process():
    # A stand-in for pytest: spawns a long child the helper's way, prints its
    # pid, and is then SIGKILLed (a timeout), so no teardown runs.
    parent = subprocess.Popen(
        [sys.executable, "-c",
         "import sys, time\n"
         f"sys.path.insert(0, {str(PACKAGE)!r})\n"
         "from magnetic_charger_gripper.testing import spawn_test_process\n"
         "child = spawn_test_process([sys.executable, '-c', 'import time; time.sleep(60)'])\n"
         "print(child.pid, flush=True)\n"
         "time.sleep(60)\n"],
        stdout=subprocess.PIPE, text=True)
    child_pid = int(parent.stdout.readline())
    assert _alive(child_pid)
    parent.send_signal(signal.SIGKILL)
    parent.wait(timeout=10)
    assert _wait_gone(child_pid), f"child {child_pid} outlived its SIGKILLed parent"


def test_kill_test_process_ends_the_whole_group():
    leader = spawn_test_process(
        [sys.executable, "-c",
         "import subprocess, sys, time\n"
         "c = subprocess.Popen([sys.executable, '-c', 'import time; time.sleep(60)'])\n"
         "print(c.pid, flush=True)\n"
         "time.sleep(60)\n"],
        stdout=subprocess.PIPE, text=True)
    grandchild = int(leader.stdout.readline())
    assert os.getpgid(grandchild) == leader.pid
    kill_test_process(leader)
    assert leader.poll() is not None
    assert _wait_gone(grandchild), "a process of the group survived"
    kill_test_process(leader)  # an exited child: no signal, no error
