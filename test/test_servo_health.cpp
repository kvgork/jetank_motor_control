// Pure state-machine tests for ServoHealth (F3.2 loss detection).

#include "gtest/gtest.h"

#include "jetank_motor_control/servo_health.hpp"

using namespace jetank_motor_control;  // NOLINT

namespace
{
// Five servos like the arm (1,2,3 arm; 4 gripper; 5 wrist roll).
ServoHealth make(double t0 = 0.0)
{
  ServoHealth h(5);
  h.start(t0);
  return h;
}

// One healthy cycle at time t: all servos read ok (and any pending torque
// check passes with torque on).
void good_cycle(ServoHealth & h, double t)
{
  for (std::size_t i = 0; i < h.size(); ++i) {
    if (h.torque_check_pending(i)) {
      h.on_torque_state(i, true);
    }
    h.on_read_ok(i, t);
  }
}
}  // namespace

TEST(ServoHealth, HealthyBusNoFault)
{
  auto h = make();
  for (int k = 1; k <= 100; ++k) {
    good_cycle(h, k * 0.02);
  }
  EXPECT_EQ(h.evaluate(2.0).fault, HealthFault::NONE);
  for (std::size_t i = 0; i < 5; ++i) {
    EXPECT_TRUE(h.write_allowed(i));
    EXPECT_EQ(h.miss_streak(i), 0u);
  }
}

TEST(ServoHealth, SingleMissSuppressesWriteAndNeedsTorqueCheck)
{
  auto h = make();
  good_cycle(h, 0.02);
  h.on_read_miss(1);
  EXPECT_EQ(h.miss_streak(1), 1u);
  EXPECT_FALSE(h.write_allowed(1));  // skipped in the same cycle
  EXPECT_TRUE(h.write_allowed(0));   // others unaffected
  EXPECT_EQ(h.evaluate(0.04).fault, HealthFault::NONE);

  // Good read alone does not re-allow writes, the torque check does.
  h.on_read_ok(1, 0.06);
  EXPECT_EQ(h.miss_streak(1), 0u);
  EXPECT_FALSE(h.write_allowed(1));
  EXPECT_TRUE(h.torque_check_pending(1));
  h.on_torque_state(1, true);
  EXPECT_TRUE(h.write_allowed(1));
}

TEST(ServoHealth, StreakCountsConsecutiveMissesAndResets)
{
  auto h = make();
  for (int k = 0; k < 7; ++k) {
    h.on_read_miss(2);
  }
  EXPECT_EQ(h.miss_streak(2), 7u);
  h.on_read_ok(2, 0.1);
  EXPECT_EQ(h.miss_streak(2), 0u);
}

TEST(ServoHealth, TimeoutIsSteadyClockNotCycleCount)
{
  // A silent bus stretches a cycle to ~120 ms: 5 cycles are 0.6 s, so a
  // "50 cycle" rule would need 6 s. Steady-clock silence trips at > 1.0 s.
  auto h = make(0.0);
  double t = 0.0;
  for (int k = 0; k < 8; ++k) {   // 8 stretched cycles = 0.96 s
    t += 0.12;
    for (std::size_t i = 0; i < 5; ++i) {
      h.on_read_miss(i);
    }
  }
  EXPECT_EQ(h.evaluate(t).fault, HealthFault::NONE);  // 0.96 s, not yet
  t += 0.12;                                          // 1.08 s
  for (std::size_t i = 0; i < 5; ++i) {
    h.on_read_miss(i);
  }
  const auto v = h.evaluate(t);
  EXPECT_EQ(v.fault, HealthFault::SILENT);
  EXPECT_GT(v.silent_s, 1.0);
  EXPECT_EQ(h.miss_streak(0), 9u);  // only 9 cycles, far from 50
}

TEST(ServoHealth, ExactlyOneSecondIsNotYetAFault)
{
  auto h = make(0.0);
  EXPECT_EQ(h.evaluate(1.0).fault, HealthFault::NONE);
  EXPECT_EQ(h.evaluate(1.0001).fault, HealthFault::SILENT);
}

TEST(ServoHealth, PartialSilenceTripsTheBus)
{
  // "Only servo 2 answers at 4.3 V": servo index 1 alive, the other four silent.
  auto h = make(0.0);
  for (int k = 1; k <= 60; ++k) {
    const double t = k * 0.02;
    h.on_read_ok(1, t);
    for (std::size_t i : {0u, 2u, 3u, 4u}) {
      h.on_read_miss(i);
    }
  }
  const auto v = h.evaluate(1.2);
  EXPECT_EQ(v.fault, HealthFault::SILENT);
  EXPECT_NE(v.servo, 1);
}

TEST(ServoHealth, Servo5AloneSilentTrips)
{
  auto h = make(0.0);
  for (int k = 1; k <= 60; ++k) {
    const double t = k * 0.02;
    for (std::size_t i = 0; i < 4; ++i) {
      h.on_read_ok(i, t);
    }
    h.on_read_miss(4);  // servo 5 is in no controller, but still counts
  }
  const auto v = h.evaluate(1.2);
  EXPECT_EQ(v.fault, HealthFault::SILENT);
  EXPECT_EQ(v.servo, 4);
}

TEST(ServoHealth, RecoveryWithTorqueLostIsFaultAndNeverReenables)
{
  auto h = make(0.0);
  good_cycle(h, 0.02);
  h.on_read_miss(3);
  h.on_read_ok(3, 0.5);          // the rail came back, servo answers...
  h.on_torque_state(3, false);   // ...but it reset: torque register reads 0
  const auto v = h.evaluate(0.52);
  EXPECT_EQ(v.fault, HealthFault::TORQUE_LOST);
  EXPECT_EQ(v.servo, 3);
  EXPECT_TRUE(h.torque_lost(3));
  EXPECT_FALSE(h.write_allowed(3));  // never writes again; start() is the only reset
  h.on_read_ok(3, 0.54);
  EXPECT_FALSE(h.write_allowed(3));
  EXPECT_EQ(h.evaluate(0.54).fault, HealthFault::TORQUE_LOST);
}

TEST(ServoHealth, RecoveryWithTorqueKeptResumesWrites)
{
  auto h = make(0.0);
  h.on_read_miss(0);
  h.on_read_ok(0, 0.3);
  EXPECT_FALSE(h.write_allowed(0));
  h.on_torque_state(0, true);
  EXPECT_TRUE(h.write_allowed(0));
  EXPECT_EQ(h.evaluate(0.3).fault, HealthFault::NONE);
}

TEST(ServoHealth, WriteSuppressedUntilTorqueCheckEvenAfterManyGoodReads)
{
  auto h = make(0.0);
  h.on_read_miss(2);
  for (int k = 1; k <= 20; ++k) {
    h.on_read_ok(2, 0.1 + k * 0.02);
    EXPECT_FALSE(h.write_allowed(2));
  }
  h.on_torque_state(2, true);
  EXPECT_TRUE(h.write_allowed(2));
}

TEST(ServoHealth, WriteReplyMissingDoesNotCount)
{
  auto h = make(0.0);
  h.on_write(0, true, false);   // TX ok, no status reply
  EXPECT_EQ(h.miss_streak(0), 0u);
  EXPECT_TRUE(h.write_allowed(0));
  EXPECT_EQ(h.evaluate(0.5).fault, HealthFault::NONE);
}

TEST(ServoHealth, WriteTxFailureCountsAsMiss)
{
  auto h = make(0.0);
  h.on_write(0, false, false);
  EXPECT_EQ(h.miss_streak(0), 1u);
  EXPECT_FALSE(h.write_allowed(0));
}

TEST(ServoHealth, WarningNamesServoAfter300msThrottledTo2s)
{
  auto h = make(0.0);
  EXPECT_FALSE(h.warn_due(0, 0.3));      // not strictly > 0.3
  EXPECT_TRUE(h.warn_due(0, 0.31));
  EXPECT_FALSE(h.warn_due(0, 1.0));      // throttled
  EXPECT_FALSE(h.warn_due(0, 2.3));
  EXPECT_TRUE(h.warn_due(0, 2.32));      // 2 s later
  h.on_read_ok(0, 2.4);
  EXPECT_FALSE(h.warn_due(0, 2.5));      // recovered
}

TEST(ServoHealth, ReadOkReturnsSteadyDtSinceLastGoodRead)
{
  auto h = make(10.0);
  EXPECT_NEAR(h.on_read_ok(0, 10.02), 0.02, 1e-9);
  h.on_read_miss(0);
  h.on_read_miss(0);
  EXPECT_NEAR(h.on_read_ok(0, 10.30), 0.28, 1e-9);  // stretched, not nominal period
}

TEST(ServoHealth, ErrByteKept)
{
  auto h = make();
  h.on_read_ok(2, 0.1, 0x20);
  EXPECT_EQ(h.last_err(2), 0x20);
  h.note_err(2, 0x04);
  EXPECT_EQ(h.last_err(2), 0x04);
}

TEST(ServoHealth, LoadDecodeSignMagnitude)
{
  EXPECT_DOUBLE_EQ(decode_servo_load_percent(0), 0.0);
  EXPECT_NEAR(decode_servo_load_percent(250), 25.0, 1e-9);
  EXPECT_NEAR(decode_servo_load_percent(0x0400 | 250), -25.0, 1e-9);
  EXPECT_NEAR(decode_servo_load_percent(1000), 100.0, 1e-9);
}

// ---- MED-5 ------------------------------------------------------------------

TEST(ServoHealth, StartClearsTorqueLost)
{
  auto h = make();
  h.on_read_miss(2);
  h.on_torque_state(2, false);
  ASSERT_TRUE(h.torque_lost(2));
  EXPECT_EQ(h.evaluate(0.1).fault, HealthFault::TORQUE_LOST);
  h.start(5.0);  // re-activation
  EXPECT_FALSE(h.torque_lost(2));
  EXPECT_FALSE(h.torque_check_pending(2));
  EXPECT_TRUE(h.write_allowed(2));
  EXPECT_EQ(h.evaluate(5.1).fault, HealthFault::NONE);
}

TEST(ServoHealth, PendingTorqueCheckWithFailingReg40ReadStillTripsSilent)
{
  auto h = make();
  good_cycle(h, 0.02);
  // From t=0.04 on, servo 3 answers position reads but its reg-40 read keeps
  // failing: the driver counts that as a miss, so no on_read_ok is recorded.
  h.on_read_miss(3);
  double t = 0.02;
  for (int k = 0; k < 49; ++k) {
    t += 0.02;
    for (std::size_t i = 0; i < 5; ++i) {
      if (i != 3) {
        h.on_read_ok(i, t);
      }
    }
    h.on_read_miss(3);
  }
  EXPECT_TRUE(h.torque_check_pending(3));
  EXPECT_FALSE(h.write_allowed(3));
  EXPECT_EQ(h.evaluate(0.98).fault, HealthFault::NONE);  // 0.96 s silent
  const HealthVerdict v = h.evaluate(1.05);              // 1.03 s silent
  EXPECT_EQ(v.fault, HealthFault::SILENT);
  EXPECT_EQ(v.servo, 3);
}

TEST(ServoHealth, TxFailureOnWriteRecoversAfterTorqueCheck)
{
  auto h = make();
  good_cycle(h, 0.02);
  h.on_write(1, false, false);  // local TX failure counts as a miss
  EXPECT_EQ(h.miss_streak(1), 1u);
  EXPECT_FALSE(h.write_allowed(1));
  EXPECT_TRUE(h.torque_check_pending(1));
  h.on_read_ok(1, 0.04);
  h.on_torque_state(1, true);
  EXPECT_TRUE(h.write_allowed(1));
  EXPECT_EQ(h.miss_streak(1), 0u);
  EXPECT_EQ(h.evaluate(0.05).fault, HealthFault::NONE);
}

TEST(ServoHealth, MissingWriteReplyIsNotAMiss)
{
  auto h = make();
  h.on_write(1, true, false);
  EXPECT_EQ(h.miss_streak(1), 0u);
  EXPECT_TRUE(h.write_allowed(1));
}
