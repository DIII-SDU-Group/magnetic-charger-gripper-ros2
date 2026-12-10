"""Static checks of the simulated board's source."""

from pathlib import Path

PACKAGE_ROOT = Path(__file__).resolve().parents[1]


def test_the_gazebo_callback_is_thread_safe_and_wall_time_throttled():
    source = (PACKAGE_ROOT / "src" / "sim_charger_gripper_node.cpp").read_text()

    assert "gz_state_mutex_" in source
    assert "last_gz_log_steady_ns_" in source
    assert "std::chrono::steady_clock" in source
    assert "RCLCPP_INFO_THROTTLE" not in source


def test_the_interlock_is_destroyed_before_its_loader():
    source = (PACKAGE_ROOT / "src" / "sim_charger_gripper_node.cpp").read_text()
    loader = source.index("std::unique_ptr<pluginlib::ClassLoader<BenchInterlock>> bench_interlock_loader_;")
    instance = source.index("std::shared_ptr<BenchInterlock> bench_interlock_;")
    # Members are destroyed in reverse order: the instance first.
    assert loader < instance
    destroy = source[source.index("void DestroyBenchInterlock()"):]
    assert destroy.index("bench_interlock_.reset()") < destroy.index("bench_interlock_loader_.reset()")
