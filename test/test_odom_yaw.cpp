// Pure tests for the IMU yaw-rate estimator (rules R1-R9, no ROS).

#include <cmath>
#include <limits>

#include "gtest/gtest.h"

#include "jetank_motor_control/odom_yaw.hpp"

using namespace jetank_motor_control;  // NOLINT

namespace
{
const double kNaN = std::numeric_limits<double>::quiet_NaN();
const double kDt = 0.01;
const Vec3 kBias{-0.0022, 0.0197, -0.0027};
const Vec3 kAccel{-0.035, -9.947, -0.925};

// Adds n samples starting at t0 (0.01 s apart); returns the time after the last.
double feed(OdomYaw & y, double t0, int n, const Vec3 & g, const Vec3 & a)
{
  for (int i = 0; i < n; ++i) {
    y.addSample(g, a, t0 + i * kDt);
  }
  return t0 + n * kDt;
}

// Stationary from t0: settle time plus a full window. Returns the end time.
double calibrate(OdomYaw & y, const Vec3 & g, const Vec3 & a, double t0 = 0.0)
{
  y.setStationary(true, t0);
  const double t = feed(y, t0, 160, g, a);
  y.takeYawRate(0.0, t - kDt);  // drain the accumulator (R7: mean since the previous call)
  return t;
}

Vec3 plus(const Vec3 & a, const Vec3 & b, double s)
{
  return {a.x + s * b.x, a.y + s * b.y, a.z + s * b.z};
}
}  // namespace

TEST(OdomYaw, DefaultsMatchContract)
{
  const OdomYawParams p;
  EXPECT_DOUBLE_EQ(p.stale_timeout_s, 0.2);
  EXPECT_DOUBLE_EQ(p.settle_s, 0.5);
  EXPECT_EQ(p.calib_samples, 100);
  EXPECT_DOUBLE_EQ(p.ema_alpha, 0.002);
  EXPECT_DOUBLE_EQ(p.accel_min, 8.5);
  EXPECT_DOUBLE_EQ(p.accel_max, 11.0);
  EXPECT_DOUBLE_EQ(p.window_gate_rad_s, 0.15);
  EXPECT_DOUBLE_EQ(p.window_std_max_rad_s, 0.01);
  EXPECT_DOUBLE_EQ(p.still_gate_rad_s, 0.03);
  EXPECT_DOUBLE_EQ(p.recal_after_s, 5.0);
}

TEST(OdomYaw, BiasRemoved)
{
  OdomYaw y;
  const double t = calibrate(y, kBias, kAccel);
  ASSERT_TRUE(y.calibrated());
  y.setStationary(false, t);
  y.addSample(kBias, kAccel, t + kDt);
  const YawRate r = y.takeYawRate(9.0, t + kDt);
  EXPECT_TRUE(r.from_imu);
  EXPECT_NEAR(r.rate, 0.0, 1e-9);
}

TEST(OdomYaw, UpMinusYMount)
{
  OdomYaw y;
  calibrate(y, kBias, kAccel);
  ASSERT_TRUE(y.calibrated());
  EXPECT_NEAR(y.up().x, -0.0035, 1e-3);
  EXPECT_NEAR(y.up().y, -0.9957, 1e-3);
  EXPECT_NEAR(y.up().z, -0.0926, 1e-3);
}

TEST(OdomYaw, SignPlusZUp)
{
  OdomYaw y;
  const Vec3 zero{0, 0, 0};
  const Vec3 a{0, 0, 9.81};
  const double t = calibrate(y, zero, a);
  y.setStationary(false, t);
  y.addSample({0, 0, 0.5}, a, t);
  EXPECT_NEAR(y.takeYawRate(0.0, t).rate, 0.5, 1e-9);
}

TEST(OdomYaw, SignMinusYUp)
{
  OdomYaw y;
  const Vec3 zero{0, 0, 0};
  const Vec3 a{0, -9.81, 0};
  const double t = calibrate(y, zero, a);
  y.setStationary(false, t);
  y.addSample({0, -0.5, 0}, a, t);
  EXPECT_NEAR(y.takeYawRate(0.0, t).rate, 0.5, 1e-9);
}

TEST(OdomYaw, NoCalibrationFallsBack)
{
  OdomYaw y;
  y.setStationary(true, 0.0);
  const double t = feed(y, 0.0, 149, kBias, kAccel);  // 50 settling + 99 window samples
  EXPECT_FALSE(y.calibrated());
  const YawRate r = y.takeYawRate(0.7, t);
  EXPECT_FALSE(r.from_imu);
  EXPECT_DOUBLE_EQ(r.rate, 0.7);
}

TEST(OdomYaw, StaleFallsBack)
{
  OdomYaw y;
  const double t = calibrate(y, kBias, kAccel);
  y.setStationary(false, t);
  y.addSample(kBias, kAccel, t);
  EXPECT_FALSE(y.takeYawRate(0.3, t + 0.25).from_imu);
  y.addSample(kBias, kAccel, t);
  EXPECT_TRUE(y.takeYawRate(0.3, t + 0.15).from_imu);
}

TEST(OdomYaw, NonFiniteDoesNotRefreshStale)
{
  OdomYaw y;
  const double t = calibrate(y, kBias, kAccel);
  y.setStationary(false, t);
  y.addSample(kBias, kAccel, t);
  y.addSample({kNaN, 0, 0}, kAccel, t + 0.25);
  const YawRate r = y.takeYawRate(0.4, t + 0.25);
  EXPECT_FALSE(r.from_imu);
  EXPECT_DOUBLE_EQ(r.rate, 0.4);
}

TEST(OdomYaw, ImplausibleAccelRejected)
{
  for (double norm : {5.0, 15.0}) {
    OdomYaw y;
    calibrate(y, kBias, {0, -norm, 0}, 0.0);
    EXPECT_FALSE(y.calibrated()) << norm;
  }
}

TEST(OdomYaw, SettleTimeRespected)
{
  OdomYaw y;
  y.setStationary(true, 0.0);
  feed(y, 0.0, 149, kBias, kAccel);  // 99 window samples after the 0.5 s settle
  EXPECT_FALSE(y.calibrated());
  y.addSample(kBias, kAccel, 1.49);
  EXPECT_TRUE(y.calibrated());
}

TEST(OdomYaw, RepeatedSetStationaryKeepsSettle)
{
  OdomYaw y;
  for (int i = 0; i < 200; ++i) {
    const double t = i * kDt;
    if (i % 2 == 0) {
      y.setStationary(true, t);
    }
    y.addSample(kBias, kAccel, t);
  }
  EXPECT_TRUE(y.calibrated());
}

TEST(OdomYaw, WindowRestartsOnInterruption)
{
  OdomYaw y;
  y.setStationary(true, 0.0);
  double t = feed(y, 0.0, 50, kBias, kAccel);
  t = feed(y, t, 60, kBias, kAccel);
  t = feed(y, t, 1, {0.2, 0, 0}, kAccel);
  feed(y, t, 60, kBias, kAccel);
  EXPECT_FALSE(y.calibrated());
}

TEST(OdomYaw, HighVarianceWindowDiscarded)
{
  OdomYaw y;
  y.setStationary(true, 0.0);
  double t = feed(y, 0.0, 50, kBias, kAccel);
  for (int i = 0; i < 100; ++i) {
    y.addSample({0.1 * i / 99.0, 0, 0}, kAccel, t + i * kDt);
  }
  t += 100 * kDt;
  EXPECT_FALSE(y.calibrated());
  EXPECT_GT(y.lastWindowMaxStd(), 0.01);
  feed(y, t, 100, kBias, kAccel);
  ASSERT_TRUE(y.calibrated());
  EXPECT_NEAR(y.bias().x, kBias.x, 1e-9);
  EXPECT_NEAR(y.bias().y, kBias.y, 1e-9);
}

TEST(OdomYaw, HoldOnlyWhenSettled)
{
  OdomYaw y;
  const double t = calibrate(y, kBias, kAccel);
  const Vec3 g = plus(kBias, y.up(), 0.02);
  y.setStationary(false, t);
  y.addSample(g, kAccel, t);
  EXPECT_NEAR(y.takeYawRate(0.0, t).rate, 0.02, 1e-9);
  y.setStationary(true, t + 0.1);
  y.addSample(g, kAccel, t + 0.4);
  EXPECT_NEAR(y.takeYawRate(0.0, t + 0.4).rate, 0.02, 1e-9);
  y.addSample(g, kAccel, t + 0.7);
  const YawRate r = y.takeYawRate(0.0, t + 0.7);
  EXPECT_TRUE(r.from_imu);
  EXPECT_EQ(r.rate, 0.0);
}

TEST(OdomYaw, HoldClearedOnStationaryChange)
{
  OdomYaw y;
  const double t = calibrate(y, kBias, kAccel);
  const Vec3 g = plus(kBias, y.up(), 0.02);
  y.addSample(g, kAccel, t);
  EXPECT_EQ(y.takeYawRate(0.0, t).rate, 0.0);  // settled: held
  y.setStationary(false, t + 0.01);
  y.setStationary(true, t + 0.02);
  const YawRate r = y.takeYawRate(0.0, t + 0.02);  // no new sample yet
  EXPECT_TRUE(r.from_imu);
  EXPECT_NEAR(r.rate, 0.02, 1e-9);
}

TEST(OdomYaw, NoSwapBeforeRecalAfter)
{
  OdomYaw y;
  const double t = calibrate(y, kBias, kAccel);
  // A constant 0.1 rad/s offset (still but outside the gate) for 4.9 s: no swap yet.
  const Vec3 g = plus(kBias, y.up(), 0.1);
  feed(y, t, 490, g, kAccel);
  EXPECT_EQ(y.recalibrations(), 0);
}

TEST(OdomYaw, HandRotationNotAbsorbed)
{
  OdomYaw y;
  const double t = calibrate(y, kBias, kAccel);
  const Vec3 b0 = y.bias();
  const Vec3 g = plus(kBias, y.up(), 0.5);
  feed(y, t, 300, g, kAccel);
  EXPECT_NEAR(y.bias().x, b0.x, 1e-9);
  EXPECT_NEAR(y.bias().y, b0.y, 1e-9);
  EXPECT_NEAR(y.bias().z, b0.z, 1e-9);
  EXPECT_NEAR(y.takeYawRate(0.0, t + 3.0 - kDt).rate, 0.5, 1e-9);
}

TEST(OdomYaw, LongHandRotationKeepsCalibration)
{
  OdomYaw y;
  const double t = calibrate(y, kBias, kAccel);
  const Vec3 g = plus(kBias, y.up(), 0.5);
  double yaw = 0.0;
  for (int i = 0; i < 800; ++i) {
    y.addSample(g, kAccel, t + i * kDt);
    if (i % 2 == 1) {
      const YawRate r = y.takeYawRate(0.0, t + i * kDt);
      ASSERT_TRUE(r.from_imu);
      yaw += r.rate * 0.02;
    }
  }
  EXPECT_NEAR(yaw, 4.0, 0.01);
  EXPECT_EQ(y.recalibrations(), 0);
}

TEST(OdomYaw, SwapOnAcceptReplacesWrongBias)
{
  OdomYaw y;
  const Vec3 wrong{kBias.x + 0.1, kBias.y, kBias.z};
  const double t = calibrate(y, wrong, kAccel);
  ASSERT_TRUE(y.calibrated());
  for (int i = 0; i < 800; ++i) {
    y.addSample(kBias, kAccel, t + i * kDt);
    if (i % 2 == 1) {
      ASSERT_TRUE(y.takeYawRate(0.0, t + i * kDt).from_imu) << i;
    }
  }
  EXPECT_EQ(y.recalibrations(), 1);
  EXPECT_NEAR(y.bias().x, kBias.x, 1e-3);
  EXPECT_NEAR(y.bias().y, kBias.y, 1e-3);
  EXPECT_NEAR(y.bias().z, kBias.z, 1e-3);
}

TEST(OdomYaw, SlowDriftBarelyMovesBias)
{
  OdomYaw y;
  const double t = calibrate(y, kBias, kAccel);
  const Vec3 b0 = y.bias();
  feed(y, t, 300, plus(kBias, y.up(), 0.02), kAccel);
  const Vec3 b1 = y.bias();
  const double d = std::sqrt(
    (b1.x - b0.x) * (b1.x - b0.x) + (b1.y - b0.y) * (b1.y - b0.y) +
    (b1.z - b0.z) * (b1.z - b0.z));
  EXPECT_LT(d, 0.01);
  EXPECT_GT(d, 0.0);
}

TEST(OdomYaw, MeanOfSamplesSinceLastQuery)
{
  OdomYaw y;
  const double t = calibrate(y, kBias, kAccel);
  y.setStationary(false, t);
  y.addSample(plus(kBias, y.up(), 0.4), kAccel, t);
  y.addSample(plus(kBias, y.up(), 0.6), kAccel, t + kDt);
  EXPECT_NEAR(y.takeYawRate(0.0, t + kDt).rate, 0.5, 1e-9);
  EXPECT_NEAR(y.takeYawRate(0.0, t + kDt).rate, 0.6, 1e-9);
}
