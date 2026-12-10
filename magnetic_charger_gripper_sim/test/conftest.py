# A ROS domain of the test session's own.
#
# pytest inherits the shell's ROS domain, often that of a running stack on
# the same host. Before any test initializes rclpy or starts a ROS
# subprocess, the session takes a coordinated free domain (domain_coordinator),
# never the inherited one or one named by a *_ROS_DOMAIN_ID variable or
# ROS_TEST_RESERVED_DOMAINS (comma separated; default 42,74), with discovery
# limited to this host; subprocesses inherit it. A session started with
# ROS_TEST_DOMAIN_ISOLATED=1 keeps its domain.

import contextlib
import os

_DOMAIN_HOLD = contextlib.ExitStack()


def _reserved_domains() -> set:
    reserved = set()
    spec = os.environ.get("ROS_TEST_RESERVED_DOMAINS", "42,74")
    for value in spec.split(","):
        if value.strip().isdigit():
            reserved.add(int(value.strip()))
    for name, value in os.environ.items():
        if (name == "ROS_DOMAIN_ID" or name.endswith("_ROS_DOMAIN_ID")) and value.strip().isdigit():
            reserved.add(int(value.strip()))
    return reserved


def _take_private_domain() -> None:
    if os.environ.get("ROS_TEST_DOMAIN_ISOLATED") == "1":
        return
    try:
        import domain_coordinator
    except ImportError:  # no ROS: nothing here can join a graph
        return
    candidates = iter([domain for domain in range(1, 101) if domain not in _reserved_domains()] * 2)
    domain = _DOMAIN_HOLD.enter_context(domain_coordinator.domain_id(lambda: next(candidates)))
    os.environ["ROS_DOMAIN_ID"] = str(domain)
    os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"] = "LOCALHOST"
    os.environ["ROS_TEST_DOMAIN_ISOLATED"] = "1"


_take_private_domain()
