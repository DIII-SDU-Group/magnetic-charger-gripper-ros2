// The bench override's interlock of the simulated board: the integrator's own
// reasons to refuse a bench OPEN (the C++ counterpart of the driver's
// magnetic_charger_gripper/bench_interlock.py).
//
// The simulated node refuses a bench OPEN unless PX4 reports the aircraft
// disarmed and landed and no latch while armed (a cable landing) has been seen
// since the last ground disarm with the gripper OPEN. An integrating stack adds
// its own checks as a pluginlib plugin of this base class, named by the node's
// `bench_interlock` parameter (for example "my_package/MyInterlock"; "" for
// none). The node creates it when it configures and destroys it when it cleans
// up or shuts down. A plugin that cannot be loaded fails the configure
// transition.

#pragma once

#include <optional>
#include <string>

#include <rclcpp_lifecycle/lifecycle_node.hpp>

namespace magnetic_charger_gripper_sim
{

class BenchInterlock
{
public:
  virtual ~BenchInterlock() = default;

  // Called once after the plugin is created: subscribe on `node` here.
  virtual void Initialize(rclcpp_lifecycle::LifecycleNode & node) = 0;

  // Why a bench OPEN must be refused now, or nullopt. `now` is
  // std::chrono::steady_clock time in seconds.
  virtual std::optional<std::string> Problem(double now) = 0;
};

}  // namespace magnetic_charger_gripper_sim
