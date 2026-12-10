// The simulated false cable latch (false_latch_fault.hpp).

#include <gtest/gtest.h>

#include <magnetic_charger_gripper_sim/false_latch_fault.hpp>

using magnetic_charger_gripper_sim::FalseLatchFault;

TEST(FalseLatchFault, OffReportsTheGazeboLatch)
{
  FalseLatchFault fault;
  fault.Configure("");
  EXPECT_FALSE(fault.OnFrame(true));
  EXPECT_TRUE(fault.ReportedClosed(true));
  EXPECT_FALSE(fault.ReportedClosed(false));
}

// CLOSED, OPEN, CLOSED, OPEN, then OPEN; the latch is dropped once.
TEST(FalseLatchFault, FlickerReplaysThePatternAndDropsTheLatch)
{
  FalseLatchFault fault;
  fault.Configure("flicker:1010");
  EXPECT_FALSE(fault.OnFrame(false));
  EXPECT_FALSE(fault.ReportedClosed(false));
  EXPECT_TRUE(fault.OnFrame(true));  // the Gazebo latch: drop it
  EXPECT_TRUE(fault.SuppressRearm());
  const bool expected[] = {true, false, true, false, false, false};
  for (int i = 0; i < 6; ++i) {
    if (i > 0) {
      EXPECT_FALSE(fault.OnFrame(false));
    }
    EXPECT_EQ(fault.ReportedClosed(false), expected[i]) << i;
    EXPECT_FALSE(fault.ReportCharging());
  }
  // Consumed for this arm cycle: a new Gazebo latch is reported as it is.
  fault.OnOpenWritten();
  EXPECT_FALSE(fault.OnFrame(true));
  EXPECT_TRUE(fault.ReportedClosed(true));
  // A new CLOSE request arms it again.
  fault.OnCloseRequested();
  EXPECT_TRUE(fault.OnFrame(true));
}

TEST(FalseLatchFault, HeldReportsClosedAndChargingWithoutSupport)
{
  FalseLatchFault fault;
  fault.Configure("held");
  EXPECT_TRUE(fault.OnFrame(true));
  for (int i = 0; i < 10; ++i) {
    if (i > 0) fault.OnFrame(false);
    EXPECT_TRUE(fault.ReportedClosed(false));
    EXPECT_TRUE(fault.ReportCharging());
  }
  fault.OnOpenWritten();
  EXPECT_FALSE(fault.ReportedClosed(false));
}

TEST(FalseLatchFault, ChangingTheParameterEndsTheFault)
{
  FalseLatchFault fault;
  fault.Configure("held");
  EXPECT_TRUE(fault.OnFrame(true));
  fault.Configure("");
  EXPECT_FALSE(fault.active());
  EXPECT_TRUE(fault.ReportedClosed(true));
  fault.Configure("flicker:xyz");
  EXPECT_EQ(fault.mode(), FalseLatchFault::Mode::kOff);
}

// A flicker fault ends once its pattern is reported; the next arm cycle may fire it again.
TEST(FalseLatchFault, FlickerEndsAfterItsPattern)
{
  FalseLatchFault fault;
  fault.Configure("flicker:10");
  EXPECT_TRUE(fault.OnFrame(true));
  EXPECT_FALSE(fault.PatternDone());
  EXPECT_FALSE(fault.OnFrame(false));
  EXPECT_FALSE(fault.PatternDone());
  EXPECT_FALSE(fault.OnFrame(false));
  EXPECT_TRUE(fault.PatternDone());
  fault.End();
  EXPECT_FALSE(fault.active());
  EXPECT_FALSE(fault.SuppressRearm());
  EXPECT_FALSE(fault.OnFrame(true));  // consumed in this arm cycle
  fault.OnCloseRequested();
  EXPECT_TRUE(fault.OnFrame(true));
}
