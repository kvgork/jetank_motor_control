// Pure state-machine tests for StallRelief (F3.3 gripper relief, F3.6 arm watch).

#include "gtest/gtest.h"

#include "jetank_motor_control/stall_relief.hpp"

using namespace jetank_motor_control;  // NOLINT

namespace
{
StallParams gripper()
{
  StallParams p;
  p.relief_ticks = 3;
  p.error_ticks = 3;
  p.no_motion_s = 0.5;
  return p;
}

// Feed fresh samples every 20 ms from t0 for `n` samples with a fixed present.
double hold(StallRelief & s, int present, int commanded, double t0, int n)
{
  double t = t0;
  for (int k = 0; k < n; ++k) {
    t += 0.02;
    s.on_sample(present, commanded, t);
  }
  return t;
}
}  // namespace

TEST(StallRelief, NoStallWhileJawIsMovingNormally)
{
  StallRelief s(gripper());
  double t = 0.0;
  int present = 300;
  for (int k = 0; k < 100; ++k) {   // 2 s of steady motion toward 200
    t += 0.02;
    present -= 2;
    s.on_sample(present, 200, t);
  }
  EXPECT_FALSE(s.stalled());
  EXPECT_EQ(s.goal_to_write(present, 200), 200);
}

TEST(StallRelief, StallsAfterNoMotionTimeAndWritesPresentMinusRelief)
{
  StallRelief s(gripper());
  // jaw on a sock at tick 215, commanded 202 (closing = lower)
  double t = hold(s, 215, 202, 0.0, 20);  // 0.4 s: not yet
  EXPECT_FALSE(s.stalled());
  EXPECT_EQ(s.goal_to_write(215, 202), 202);
  t = hold(s, 215, 202, t, 10);           // 0.6 s total
  EXPECT_TRUE(s.stalled());
  EXPECT_EQ(s.goal_to_write(215, 202), 212);  // present - 3, toward the commanded side
}

TEST(StallRelief, OneTickJitterDoesNotDefeatTheTimer)
{
  StallRelief s(gripper());
  double t = 0.0;
  for (int k = 0; k < 40; ++k) {
    t += 0.02;
    s.on_sample(215 + (k % 2), 202, t);  // +-1 tick jitter
  }
  EXPECT_TRUE(s.stalled());
}

TEST(StallRelief, ReliefIsAlsoUpwardWhenCommandedAbovePresent)
{
  StallRelief s(gripper());
  hold(s, 300, 330, 0.0, 30);
  EXPECT_TRUE(s.stalled());
  EXPECT_EQ(s.goal_to_write(300, 330), 303);
}

TEST(StallRelief, ReliefFollowsAMovingPresentTick)
{
  StallRelief s(gripper());
  double t = hold(s, 215, 202, 0.0, 30);
  ASSERT_TRUE(s.stalled());
  // sock lost: the jaw creeps down under the relief; relief tracks present
  // every cycle and the stall decision survives the motion.
  int present = 215;
  for (int k = 0; k < 3; ++k) {
    t += 0.02;
    present -= 3;
    s.on_sample(present, 202, t);
    EXPECT_TRUE(s.stalled());
    EXPECT_EQ(s.goal_to_write(present, 202), present - 3);
  }
}

TEST(StallRelief, ReliefNeverOvershootsTheCommandedGoal)
{
  StallRelief s(gripper());
  hold(s, 205, 202, 0.0, 30);  // error exactly 3
  ASSERT_TRUE(s.stalled());
  EXPECT_EQ(s.goal_to_write(204, 202), 202);  // present - 3 = 201 would overshoot
}

TEST(StallRelief, ReleasesWhenErrorEnds)
{
  StallRelief s(gripper());
  double t = hold(s, 215, 202, 0.0, 30);
  ASSERT_TRUE(s.stalled());
  s.on_sample(203, 202, t + 0.02);   // reached the goal (error 1 < 3)
  EXPECT_FALSE(s.stalled());
  EXPECT_EQ(s.goal_to_write(203, 202), 202);  // commanded goal again, nothing latched
}

TEST(StallRelief, ReleasesWhenCommandedGoalChanges)
{
  StallRelief s(gripper());
  double t = hold(s, 215, 202, 0.0, 30);
  ASSERT_TRUE(s.stalled());
  s.on_sample(215, 437, t + 0.02);   // new command: open
  EXPECT_FALSE(s.stalled());
  EXPECT_EQ(s.goal_to_write(215, 437), 437);
}

TEST(StallRelief, NoTimerProgressOnAMiss)
{
  StallRelief s(gripper());
  double t = hold(s, 215, 202, 0.0, 20);  // 0.4 s of no motion
  s.on_miss();                             // read miss resets the timer
  // Another 0.4 s of fresh samples is below 0.5 s from the restart.
  t = hold(s, 215, 202, t + 0.3, 20);      // wall time passed during the miss
  EXPECT_FALSE(s.stalled());
  hold(s, 215, 202, t, 10);
  EXPECT_TRUE(s.stalled());
}

TEST(StallRelief, MissDropsAnActiveStall)
{
  StallRelief s(gripper());
  hold(s, 215, 202, 0.0, 30);
  ASSERT_TRUE(s.stalled());
  s.on_miss();
  EXPECT_FALSE(s.stalled());
  EXPECT_EQ(s.goal_to_write(215, 202), 202);
}

TEST(StallRelief, ReliefTicksZeroNeverChangesTheGoal)
{
  StallParams p;  // relief off
  StallRelief s(p);
  hold(s, 215, 202, 0.0, 40);
  EXPECT_TRUE(s.stalled());  // still flags
  EXPECT_FALSE(s.relief_enabled());
  EXPECT_EQ(s.goal_to_write(215, 202), 202);
}

TEST(StallRelief, ArmWatchNeedsMoreThan15TicksAnd2Seconds)
{
  StallParams p;
  p.relief_ticks = 0;
  p.error_ticks = 16;     // "goal error > 15"
  p.no_motion_s = 2.0;
  StallRelief s(p);
  double t = hold(s, 500, 515, 0.0, 150);  // error 15 -> never
  EXPECT_FALSE(s.stalled());
  t = hold(s, 500, 520, t, 90);            // error 20, 1.8 s
  EXPECT_FALSE(s.stalled());
  hold(s, 500, 520, t, 20);                // > 2.0 s
  EXPECT_TRUE(s.stalled());
}
