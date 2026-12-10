"""Loading the integrator's bench interlock (no ROS graph)."""

import sys
import types
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from magnetic_charger_gripper.bench_interlock import BenchInterlock, load_bench_interlock  # noqa: E402


class FakeNode:
    def __init__(self):
        self.destroyed = []

    def destroy_subscription(self, subscription):
        self.destroyed.append(subscription)


class Refusing(BenchInterlock):
    def __init__(self, node):
        super().__init__(node)
        self.subscriptions = ["a", "b"]

    def problem(self, now):
        return f"refused at {now:.0f}"


@pytest.fixture
def module(monkeypatch):
    fake = types.ModuleType("fake_interlocks")
    fake.Refusing = Refusing
    fake.NotAnInterlock = type("NotAnInterlock", (), {"__init__": lambda self, node: None})
    monkeypatch.setitem(sys.modules, "fake_interlocks", fake)
    return fake


def test_an_empty_spec_is_no_interlock():
    assert load_bench_interlock("", FakeNode()) is None
    assert load_bench_interlock("  ", FakeNode()) is None


def test_a_class_is_loaded_with_the_node_and_destroys_its_subscriptions(module):
    node = FakeNode()
    interlock = load_bench_interlock("fake_interlocks:Refusing", node)
    assert interlock.node is node and interlock.problem(12.0) == "refused at 12"
    interlock.destroy()
    assert node.destroyed == ["a", "b"]


def test_the_base_class_allows():
    assert BenchInterlock(FakeNode()).problem(0.0) is None


@pytest.mark.parametrize("spec, error", [
    ("fake_interlocks", ValueError),
    ("fake_interlocks:", ValueError),
    (":Refusing", ValueError),
    ("fake_interlocks:Missing", AttributeError),
    ("no_such_module_anywhere:Interlock", ModuleNotFoundError),
    ("fake_interlocks:NotAnInterlock", TypeError),
])
def test_a_bad_spec_raises(module, spec, error):
    with pytest.raises(error):
        load_bench_interlock(spec, FakeNode())
