// The simulated board's command state and OPEN gate: the same rules as the
// driver (magnetic_charger_gripper test/test_gripper_safety.py).

#include <gtest/gtest.h>

#include <algorithm>
#include <functional>
#include <memory>
#include <random>
#include <string>
#include <utility>
#include <vector>

#include <magnetic_charger_gripper_sim/gripper_safety.hpp>

namespace safety = magnetic_charger_gripper_sim::gripper_safety;

namespace
{

constexpr uint8_t kArmed = 2;
constexpr uint8_t kDisarmed = 1;

struct Fixture
{
  std::vector<std::string> writes;
  safety::Px4State px4;
  safety::GripperController controller{
    [this](const std::string & command) {writes.push_back(command); return true;},
    &px4, nullptr, false};

  void Perched(double t)
  {
    px4.OnVehicleStatus(kDisarmed, t);
    px4.OnLandDetected(true, true, true, false, t);
    px4.OnPositionSetpoint(-0.12, 100.0, t);
  }

  void Flying(double t, double thrust = 0.8, double acceleration_up = 0.0)
  {
    px4.OnVehicleStatus(kArmed, t);
    px4.OnLandDetected(false, false, false, false, t);
    px4.OnPositionSetpoint(-thrust, -acceleration_up, t);
  }

  int Opens() const
  {
    int count = 0;
    for (const auto & write : writes) {
      count += write == "open";
    }
    return count;
  }
};

}  // namespace

TEST(SimGripperSafety, NothingIsCommandedBeforeTheFirstBoardStatus)
{
  Fixture f;
  f.Perched(0.0);
  f.controller.LinkOpened(0.0);
  for (int step = 0; step < 10; ++step) {
    f.controller.Tick(step * 0.5);
  }
  EXPECT_TRUE(f.writes.empty());
  EXPECT_EQ(f.controller.command(), safety::kCommandUnknown);
  EXPECT_EQ(f.controller.State(5.0).board_status, safety::kBoardStatusUnknown);
}

TEST(SimGripperSafety, AClosedStatusSetsCloseAndCommandsItOnce)
{
  Fixture f;
  f.Perched(0.0);
  f.controller.LinkOpened(0.0);
  f.controller.BoardFrame(safety::kStatusClosed, 0.5);
  EXPECT_EQ(f.controller.command(), safety::kCommandClose);
  EXPECT_EQ(f.writes, std::vector<std::string>{"close"});
}

TEST(SimGripperSafety, RestartAndLifecycleCyclesWhileLatchedNeverCommandOpen)
{
  for (int seed = 0; seed < 50; ++seed) {
    std::mt19937 rng(seed);
    std::vector<std::string> writes;
    safety::Px4State px4;
    auto make = [&]() {
        return std::make_unique<safety::GripperController>(
          [&writes](const std::string & command) {writes.push_back(command); return true;},
          &px4, nullptr, false);
      };
    auto controller = make();
    double now = 0.0;
    for (int step = 0; step < 60; ++step) {
      now += 0.1 + (rng() % 100) / 70.0;
      px4.OnVehicleStatus(kDisarmed, now);
      px4.OnLandDetected(true, true, true, false, now);
      switch (rng() % 8) {
        case 0: controller = make(); controller->LinkOpened(now); break;
        case 1: controller->LinkOpened(now); break;
        case 2: controller->LinkClosed(now); break;
        case 3: controller->BoardFrame(safety::kStatusClosed, now); break;
        case 4: controller->Tick(now); break;
        case 5: controller->Request(safety::kCommandOpen, now); break;
        case 6: controller->Request(safety::kCommandClose, now); break;
        default: now += 5.0; controller->Tick(now); break;
      }
    }
    for (const auto & write : writes) {
      ASSERT_NE(write, "open") << "seed " << seed;
    }
  }
}

TEST(SimGripperSafety, OpenIsRefusedWhileLatchedAndDisarmed)
{
  Fixture f;
  f.Perched(0.0);
  f.controller.LinkOpened(0.0);
  f.controller.BoardFrame(safety::kStatusClosed, 0.0);
  const auto result = f.controller.Request(safety::kCommandOpen, 0.1);
  EXPECT_EQ(result.code, safety::kResponseRefused);
  EXPECT_NE(result.message.find("CLOSED"), std::string::npos);
  EXPECT_NE(result.message.find("disarmed"), std::string::npos);
  EXPECT_EQ(f.controller.last_refusal_reason(), result.message);
  EXPECT_EQ(f.Opens(), 0);
}

TEST(SimGripperSafety, OpenIsRefusedForEveryFailedFlightCondition)
{
  struct Case
  {
    std::function<void(Fixture &, double)> setup;
    std::string phrase;
  };
  const std::vector<Case> cases{
    {[](Fixture & f, double t) {f.Flying(t); f.px4.OnLandDetected(true, false, false, false, t);}, "landed"},
    {[](Fixture & f, double t) {f.Flying(t); f.px4.OnLandDetected(false, true, false, false, t);}, "maybe landed"},
    {[](Fixture & f, double t) {f.Flying(t); f.px4.OnLandDetected(false, false, true, false, t);}, "ground contact"},
    {[](Fixture & f, double t) {f.Flying(t); f.px4.OnLandDetected(false, false, false, true, t);}, "free fall"},
    {[](Fixture & f, double t) {f.Flying(t, 0.12);}, "below 0.15"},
    {[](Fixture & f, double t) {f.Flying(t, 0.5, -0.5 * safety::kGravity);}, "70% of its hover thrust"},
    {[](Fixture & f, double t) {f.Flying(t, 0.3, -100.0);}, "no flight thrust"},
    {[](Fixture & f, double t) {f.Flying(t - 3.0);}, "vehicle status is 3.0 s old"},
    {[](Fixture & f, double t) {f.Flying(t); f.px4.OnPositionSetpoint(-0.8, 0.0, t - 1.5);}, "1.5 s old"},
    {[](Fixture &, double) {}, "no PX4 vehicle status"},
  };
  for (const auto & item : cases) {
    Fixture f;
    f.controller.LinkOpened(10.0);
    f.controller.BoardFrame(safety::kStatusClosed, 10.0);
    item.setup(f, 10.0);
    const auto result = f.controller.Request(safety::kCommandOpen, 10.0);
    EXPECT_EQ(result.code, safety::kResponseRefused) << item.phrase;
    EXPECT_NE(result.message.find(item.phrase), std::string::npos) << result.message;
    EXPECT_EQ(f.Opens(), 0);
  }
}

TEST(SimGripperSafety, OpenIsAcceptedInFlightWithThrust)
{
  Fixture f;
  f.Perched(0.0);
  f.controller.LinkOpened(0.0);
  f.controller.BoardFrame(safety::kStatusClosed, 0.0);
  f.Flying(5.0, 0.9, 1.0);
  const auto result = f.controller.Request(safety::kCommandOpen, 5.0);
  EXPECT_EQ(result.code, safety::kResponseSuccess) << result.message;
  EXPECT_EQ(f.writes.back(), "open");
  f.controller.BoardFrame(safety::kStatusOpen, 5.8);
  EXPECT_EQ(f.controller.command(), safety::kCommandOpen);
}

TEST(SimGripperSafety, AnUnconfirmedOpenIsWithdrawnWhenPx4StopsReportingFlight)
{
  Fixture f;
  f.controller.LinkOpened(0.0);
  f.controller.BoardFrame(safety::kStatusClosed, 0.0);
  f.Flying(1.0);
  ASSERT_EQ(f.controller.Request(safety::kCommandOpen, 1.0).code, safety::kResponseSuccess);
  f.Perched(1.3);
  f.controller.Tick(1.5);
  EXPECT_EQ(f.controller.command(), safety::kCommandClose);
  EXPECT_NE(f.controller.last_refusal_reason().find("withdrawn"), std::string::npos);
  EXPECT_EQ(f.writes, (std::vector<std::string>{"close", "open", "close"}));
}

TEST(SimGripperSafety, CloseIsAlwaysAccepted)
{
  Fixture f;
  f.Perched(0.0);
  f.controller.LinkOpened(0.0);
  f.controller.BoardFrame(safety::kStatusClosed, 0.0);
  EXPECT_EQ(f.controller.Request(safety::kCommandClose, 0.1).code, safety::kResponseSuccess);
  f.Flying(1.0);
  EXPECT_EQ(f.controller.Request(safety::kCommandClose, 1.0).code, safety::kResponseSuccess);
}

TEST(SimGripperSafety, CommandsBeforeTheFirstStatusAreErrors)
{
  Fixture f;
  f.Flying(0.0);
  f.controller.LinkOpened(0.0);
  EXPECT_EQ(f.controller.Request(safety::kCommandOpen, 0.1).code, safety::kResponseError);
  EXPECT_EQ(f.controller.Request(safety::kCommandClose, 0.2).code, safety::kResponseError);
  EXPECT_TRUE(f.writes.empty());
  // The recorded CLOSE survives an OPEN board status (armed, not latched).
  f.controller.BoardFrame(safety::kStatusOpen, 0.5);
  EXPECT_EQ(f.controller.command(), safety::kCommandClose);
}

TEST(SimGripperSafety, BenchOverrideRules)
{
  Fixture f;
  f.Perched(0.0);
  f.controller.LinkOpened(0.0);
  f.controller.BoardFrame(safety::kStatusClosed, 0.0);
  EXPECT_EQ(
    f.controller.BenchOpen(std::string("the state estimate puts the aircraft on the cable"), 0.1).code,
    safety::kResponseRefused);
  f.px4.OnVehicleStatus(kArmed, 0.2);
  EXPECT_EQ(f.controller.BenchOpen(std::nullopt, 0.2).code, safety::kResponseRefused);
  f.Perched(0.3);
  EXPECT_EQ(f.Opens(), 0);
  EXPECT_EQ(f.controller.BenchOpen(std::nullopt, 0.3).code, safety::kResponseSuccess);
  EXPECT_EQ(f.writes.back(), "open");
  // The window expires with the board still CLOSED: withdrawn.
  for (int step = 1; step < 10; ++step) {
    f.Perched(0.3 + step * 0.5);
    f.controller.Tick(0.3 + step * 0.5);
  }
  EXPECT_EQ(f.controller.command(), safety::kCommandClose);
  EXPECT_EQ(f.controller.Request(safety::kCommandOpen, 6.0).code, safety::kResponseRefused);
}

TEST(SimGripperSafety, BenchIsRefusedAfterACableLandingUntilAGroundDisarm)
{
  Fixture f;
  f.Flying(0.0);
  f.controller.LinkOpened(0.0);
  f.controller.BoardFrame(safety::kStatusOpen, 0.0);
  f.controller.Request(safety::kCommandClose, 0.1);
  f.controller.BoardFrame(safety::kStatusClosed, 1.0);
  EXPECT_TRUE(f.controller.cable_latch_in_flight());
  f.Perched(5.0);
  const auto refused = f.controller.BenchOpen(std::nullopt, 5.0);
  EXPECT_EQ(refused.code, safety::kResponseRefused);
  EXPECT_NE(refused.message.find("cable landing"), std::string::npos);
  f.Flying(10.0);
  ASSERT_EQ(f.controller.Request(safety::kCommandOpen, 10.0).code, safety::kResponseSuccess);
  f.controller.BoardFrame(safety::kStatusOpen, 10.8);
  f.Perched(60.0);
  f.controller.BoardFrame(safety::kStatusOpen, 60.0);
  EXPECT_FALSE(f.controller.cable_latch_in_flight());
}

TEST(SimGripperSafety, TheOperatorOverrideOpensOnTheCableWithAWarnAndIsNotWithdrawn)
{
  std::vector<std::string> writes;
  std::vector<std::pair<int, std::string>> logs;
  safety::Px4State px4;
  safety::GripperController controller{
    [&writes](const std::string & command) {writes.push_back(command); return true;},
    &px4, [&logs](int level, const std::string & message) {logs.emplace_back(level, message);}, false};
  auto perched = [&px4](double t) {
      px4.OnVehicleStatus(kDisarmed, t);
      px4.OnLandDetected(true, true, true, false, t);
      px4.OnPositionSetpoint(-0.12, 100.0, t);
    };
  perched(0.0);
  controller.LinkOpened(0.0);
  controller.BoardFrame(safety::kStatusClosed, 0.1);

  // Without the override (mission trees, the MCP, the CLI): refused.
  EXPECT_EQ(controller.Request(safety::kCommandOpen, 0.2).code, safety::kResponseRefused);
  EXPECT_EQ(std::count(writes.begin(), writes.end(), "open"), 0);

  const auto result = controller.Request(safety::kCommandOpen, 0.3, true);
  ASSERT_EQ(result.code, safety::kResponseSuccess) << result.message;
  EXPECT_NE(result.message.find("operator override"), std::string::npos);
  EXPECT_NE(result.message.find("CLOSED (latched)"), std::string::npos);
  EXPECT_NE(result.message.find("disarmed"), std::string::npos);
  EXPECT_EQ(writes.back(), "open");
  EXPECT_TRUE(controller.open_override());
  bool warned = false;
  for (const auto & [level, message] : logs) {
    warned = warned || (level == 1 && message.find("OPERATOR OVERRIDE") != std::string::npos &&
      message.find("PX4 reports the aircraft disarmed") != std::string::npos);
  }
  EXPECT_TRUE(warned);

  // Board CLOSED, PX4 disarmed, frames going stale: never withdrawn.
  for (int step = 1; step <= 20; ++step) {
    const double t = 0.3 + step * 0.5;
    perched(t);
    if (step < 8 || step > 14) {
      controller.BoardFrame(safety::kStatusClosed, t);
    }
    controller.Tick(t);
    ASSERT_EQ(controller.command(), safety::kCommandOpen) << step;
  }
  EXPECT_EQ(std::count(writes.begin(), writes.end(), "close"), 1);  // the adoption only
  EXPECT_EQ(controller.last_refusal_reason().find("withdrawn"), std::string::npos);

  // Only a CLOSE ends it; then the gate applies again.
  EXPECT_EQ(controller.Request(safety::kCommandClose, 11.0).code, safety::kResponseSuccess);
  EXPECT_FALSE(controller.open_override());
  EXPECT_EQ(writes.back(), "close");
  EXPECT_EQ(controller.Request(safety::kCommandOpen, 11.1).code, safety::kResponseRefused);
}

TEST(SimGripperSafety, ARestartAfterAnOperatorOpenAdoptsTheBoardAndNeverCommandsOpen)
{
  Fixture first;
  first.Perched(0.0);
  first.controller.LinkOpened(0.0);
  first.controller.BoardFrame(safety::kStatusClosed, 0.1);
  ASSERT_EQ(first.controller.Request(safety::kCommandOpen, 0.2, true).code, safety::kResponseSuccess);

  Fixture restarted;  // a new process: the board still reports CLOSED
  restarted.Perched(1.0);
  restarted.controller.LinkOpened(1.0);
  for (int step = 0; step < 20; ++step) {
    const double t = 1.0 + step * 0.5;
    restarted.Perched(t);
    restarted.controller.BoardFrame(safety::kStatusClosed, t);
    restarted.controller.Tick(t);
  }
  EXPECT_EQ(restarted.controller.command(), safety::kCommandClose);
  EXPECT_FALSE(restarted.controller.open_override());
  EXPECT_EQ(restarted.Opens(), 0);
}

TEST(SimGripperSafety, TheOperatorOverrideNeedsTheSimulatedBoard)
{
  Fixture f;
  f.Perched(0.0);
  const auto result = f.controller.Request(safety::kCommandOpen, 0.1, true);
  EXPECT_EQ(result.code, safety::kResponseError);
  EXPECT_EQ(result.message.rfind("operator OPEN not sent", 0), 0u);
  EXPECT_EQ(f.controller.command(), safety::kCommandUnknown);
  EXPECT_TRUE(f.writes.empty());
}
