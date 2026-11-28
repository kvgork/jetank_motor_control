// Pure-function tests for the forward duty map (frozen contract points (0)-(6)).

#include <algorithm>
#include <cmath>
#include <limits>

#include "gtest/gtest.h"

#include "jetank_motor_control/duty_map.hpp"

using namespace jetank_motor_control;  // NOLINT

namespace
{
const double kNaN = std::numeric_limits<double>::quiet_NaN();
const double kInf = std::numeric_limits<double>::infinity();

DutyMapParams defaults() {return DutyMapParams{};}

// Old Motor::setValue with beta = 0: signed byte, before the 0..255 clamp.
int legacy_motor(double value, double alpha)
{
  return static_cast<int>(255.0 * (alpha * value + 0.0));
}

// The pre-F2 pipeline, copied from the old robot_controller.cpp
// (cmdVelCallback) + Motor::setValue (alpha, beta = 0): returns the signed
// byte (sign * speed) that was written to the PWM channel.
void legacy_bytes(
  double lin, double ang, const DutyMapParams & p, int & left_byte, int & right_byte)
{
  lin = std::max(-p.max_linear_velocity, std::min(p.max_linear_velocity, lin));
  ang = std::max(-p.max_angular_velocity, std::min(p.max_angular_velocity, ang));
  double left_vel = lin - (ang * p.track_width / 2.0);
  double right_vel = lin + (ang * p.track_width / 2.0);
  const double max_wheel_vel = std::max(std::abs(left_vel), std::abs(right_vel));
  if (max_wheel_vel > p.max_linear_velocity) {
    left_vel = left_vel / max_wheel_vel * p.max_linear_velocity;
    right_vel = right_vel / max_wheel_vel * p.max_linear_velocity;
  }
  left_vel = std::clamp(left_vel / p.max_linear_velocity, -1.0, 1.0);
  right_vel = std::clamp(right_vel / p.max_linear_velocity, -1.0, 1.0);
  left_byte = legacy_motor(left_vel, p.left_alpha);
  right_byte = legacy_motor(right_vel, p.right_alpha);
  left_byte = std::max(-255, std::min(255, left_byte));
  right_byte = std::max(-255, std::min(255, right_byte));
}

int signed_byte(double duty) {return duty_sign(duty) * duty_to_byte(duty);}
}  // namespace

// ---- (0) sanitise -----------------------------------------------------------
TEST(DutyMap, NonFiniteIsInvalidAndZero)
{
  const double bad[][2] = {{kNaN, 0.0}, {0.0, kNaN}, {kInf, 0.0}, {0.0, -kInf}, {kNaN, kNaN}};
  for (const auto & b : bad) {
    const auto c = map_twist(b[0], b[1], defaults());
    EXPECT_FALSE(c.valid);
    EXPECT_EQ(c.left_duty, 0.0);
    EXPECT_EQ(c.right_duty, 0.0);
  }
}

TEST(DutyMap, FiniteIsValid)
{
  EXPECT_TRUE(map_twist(0.1, 0.1, defaults()).valid);
  EXPECT_TRUE(map_twist(0.0, 0.0, defaults()).valid);
}

// ---- (1) clamp + desaturation ----------------------------------------------
TEST(DutyMap, ClampsToMaxVelocities)
{
  const auto c = map_twist(5.0, 0.0, defaults());
  EXPECT_DOUBLE_EQ(c.left_duty, 1.0);
  EXPECT_DOUBLE_EQ(c.right_duty, 1.0);
  const auto s = map_twist(0.0, 50.0, defaults());  // clamped to 2 rad/s
  EXPECT_DOUBLE_EQ(s.right_duty, 2.0 * 0.11 / 2.0);
  EXPECT_DOUBLE_EQ(s.left_duty, -2.0 * 0.11 / 2.0);
}

TEST(DutyMap, DesaturationKeepsRatioAndHitsOne)
{
  // lin 0.95, ang 2 -> wheels 0.95 -/+ 0.11 = 0.84 / 1.06 -> scaled to 0.7925 / 1
  const auto c = map_twist(0.95, 2.0, defaults());
  EXPECT_NEAR(c.right_duty, 1.0, 1e-12);
  EXPECT_NEAR(c.left_duty / c.right_duty, 0.84 / 1.06, 1e-12);
  // desaturated twist keeps the same ratio angular/linear
  EXPECT_NEAR(c.angular / c.linear, 2.0 / 0.95, 1e-12);
}

TEST(DutyMap, DesaturationTargetsMaxDuty)
{
  auto p = defaults();
  p.max_duty = 0.6;
  const auto c = map_twist(1.0, 0.0, p);
  EXPECT_NEAR(c.left_duty, 0.6, 1e-12);
  EXPECT_NEAR(c.right_duty, 0.6, 1e-12);
  EXPECT_NEAR(c.linear, 0.6, 1e-12);
  // Below the cap nothing changes
  const auto d = map_twist(0.3, 0.0, p);
  EXPECT_NEAR(d.left_duty, 0.3, 1e-12);
}

TEST(DutyMap, DesaturationWithInterceptNeverExceedsMaxDuty)
{
  auto p = defaults();
  p.intercept_straight = 0.3;
  p.max_duty = 0.8;
  const auto c = map_twist(1.0, 1.5, p);
  EXPECT_NEAR(std::max(std::fabs(c.left_duty), std::fabs(c.right_duty)), 0.8, 1e-12);
  EXPECT_LE(std::fabs(c.left_duty), 0.8 + 1e-12);
}

// ---- (2) mode ---------------------------------------------------------------
TEST(DutyMap, ModeSwitch)
{
  EXPECT_EQ(map_twist(0.0, 1.0, defaults()).mode, DriveMode::kSpin);
  EXPECT_EQ(map_twist(0.019, 1.0, defaults()).mode, DriveMode::kSpin);
  EXPECT_EQ(map_twist(-0.019, -1.0, defaults()).mode, DriveMode::kSpin);
  EXPECT_EQ(map_twist(0.02, 1.0, defaults()).mode, DriveMode::kDrive);
  EXPECT_EQ(map_twist(0.2, 1.0, defaults()).mode, DriveMode::kDrive);
  EXPECT_EQ(map_twist(0.0, 0.0, defaults()).mode, DriveMode::kDrive);
  EXPECT_EQ(map_twist(0.3, 0.0, defaults()).mode, DriveMode::kDrive);
}

TEST(DutyMap, ModeRequiresOppositeWheelSigns)
{
  // Both wheels forward (0.019 - 0.0055 > 0): a drive, not a spin
  const auto drive = map_twist(0.019, 0.1, defaults());
  EXPECT_EQ(drive.mode, DriveMode::kDrive);
  const auto spin = map_twist(0.0, 1.0, defaults());
  EXPECT_EQ(spin.mode, DriveMode::kSpin);
  // One wheel exactly zero while w != 0 counts as spin: v = w * track / 2
  auto p = defaults();
  p.track_width = 0.2;
  const auto pivot = map_twist(0.01, 0.1, p);  // left = 0.01 - 0.01 = 0
  EXPECT_EQ(pivot.mode, DriveMode::kSpin);
}

TEST(DutyMap, ModeSelectsIntercept)
{
  auto p = defaults();
  p.intercept_straight = 0.2;
  p.intercept_spin = 0.5;
  const auto spin = map_twist(0.0, 1.0, p);
  const double wheel = 1.0 * 0.11 / 2.0;
  EXPECT_NEAR(spin.right_duty, 0.5 + 0.5 * wheel, 1e-12);
  EXPECT_NEAR(spin.left_duty, -(0.5 + 0.5 * wheel), 1e-12);
  const auto drive = map_twist(0.4, 0.0, p);
  EXPECT_NEAR(drive.left_duty, 0.2 + 0.8 * 0.4, 1e-12);
}

// ---- (3) floor --------------------------------------------------------------
TEST(DutyMap, FloorZeroesTrackBelowFloor)
{
  auto p = defaults();
  p.min_wheel_speed_straight = 0.1;
  const auto below = map_twist(0.05, 0.0, p);
  EXPECT_EQ(below.left_duty, 0.0);
  EXPECT_EQ(below.right_duty, 0.0);
  EXPECT_TRUE(below.left_floored);
  EXPECT_TRUE(below.right_floored);
  const auto above = map_twist(0.1, 0.0, p);  // equal to the floor is not below
  EXPECT_NEAR(above.left_duty, 0.1, 1e-12);
  EXPECT_FALSE(above.left_floored);
}

TEST(DutyMap, FloorIsPerTrackAndPerMode)
{
  auto p = defaults();
  p.min_wheel_speed_straight = 0.2;
  // arc: left wheel 0.3 - 0.25*... use ang so left slow, right fast
  const auto arc = map_twist(0.15, 2.0, p);  // left 0.04, right 0.26
  EXPECT_EQ(arc.mode, DriveMode::kDrive);
  EXPECT_EQ(arc.left_duty, 0.0);
  EXPECT_TRUE(arc.left_floored);
  EXPECT_GT(arc.right_duty, 0.0);
  EXPECT_EQ(arc.left_speed, 0.0);

  // Spin uses the spin floor only (straight floor is irrelevant)
  p.min_wheel_speed_spin = 0.0;
  const auto spin = map_twist(0.0, 1.0, p);  // wheels +-0.055 < straight floor
  EXPECT_NE(spin.right_duty, 0.0);
  p.min_wheel_speed_spin = 0.06;
  const auto spin2 = map_twist(0.0, 1.0, p);
  EXPECT_EQ(spin2.right_duty, 0.0);
  EXPECT_EQ(spin2.left_duty, 0.0);
}

// ---- (4) forward map --------------------------------------------------------
TEST(DutyMap, ForwardMapWithIntercept)
{
  auto p = defaults();
  p.intercept_straight = 0.25;
  const auto f = map_twist(0.4, 0.0, p);
  EXPECT_NEAR(f.left_duty, 0.25 + 0.75 * 0.4, 1e-12);
  const auto r = map_twist(-0.4, 0.0, p);
  EXPECT_NEAR(r.left_duty, -(0.25 + 0.75 * 0.4), 1e-12);
  EXPECT_NEAR(r.right_duty, r.left_duty, 1e-12);
}

TEST(DutyMap, ZeroCommandIsZeroForAnyAlphaAndIntercept)
{
  const double alphas[] = {0.0, 0.5, 1.0, 1.7};
  const double icpts[] = {0.0, 0.3, 0.9};
  for (double a : alphas) {
    for (double i : icpts) {
      auto p = defaults();
      p.left_alpha = a;
      p.right_alpha = a + 0.1;
      p.intercept_straight = i;
      p.intercept_spin = i;
      const auto c = map_twist(0.0, 0.0, p);
      EXPECT_TRUE(c.valid);
      EXPECT_EQ(c.left_duty, 0.0);
      EXPECT_EQ(c.right_duty, 0.0);
      EXPECT_EQ(signed_byte(c.left_duty), 0);
    }
  }
}

TEST(DutyMap, StraightLineOneTrackZeroOtherNonZero)
{
  // pure spin of exactly equal and opposite wheels never makes a wheel 0
  const auto c = map_twist(0.0, 1.0, defaults());
  EXPECT_LT(c.left_duty, 0.0);
  EXPECT_GT(c.right_duty, 0.0);
}

// ---- (5) trim ---------------------------------------------------------------
TEST(DutyMap, AlphaTrimPerSide)
{
  auto p = defaults();
  p.left_alpha = 0.8;
  p.right_alpha = 1.0;
  const auto c = map_twist(0.5, 0.0, p);
  EXPECT_NEAR(c.left_duty, 0.4, 1e-12);
  EXPECT_NEAR(c.right_duty, 0.5, 1e-12);
}

TEST(DutyMap, TrimNeverExceedsOne)
{
  auto p = defaults();
  p.left_alpha = 1.5;
  const auto c = map_twist(1.0, 0.0, p);
  EXPECT_DOUBLE_EQ(c.left_duty, 1.0);
}

TEST(DutyMap, AlphaAboveOneNeverExceedsMaxDuty)
{
  auto p = defaults();
  p.max_duty = 0.5;
  p.left_alpha = 1.2;
  p.right_alpha = 1.2;
  for (double lin : {0.1, 0.4, 0.5, 1.0}) {
    for (double ang : {0.0, 1.0, -2.0}) {
      const auto c = map_twist(lin, ang, p);
      EXPECT_LE(std::fabs(c.left_duty), 0.5) << lin << " " << ang;
      EXPECT_LE(std::fabs(c.right_duty), 0.5) << lin << " " << ang;
    }
  }
  EXPECT_DOUBLE_EQ(map_twist(1.0, 0.0, p).left_duty, 0.5);
}

TEST(DutyMap, NonFiniteMaxDutyMeansNoMotion)
{
  auto p = defaults();
  p.max_duty = kNaN;
  const auto c = map_twist(0.5, 0.0, p);
  EXPECT_EQ(c.left_duty, 0.0);
  EXPECT_EQ(c.right_duty, 0.0);
}

// ---- (6) quantisation -------------------------------------------------------
TEST(DutyMap, Quantisation)
{
  EXPECT_EQ(duty_to_byte(0.0), 0);
  EXPECT_EQ(duty_to_byte(0.003), 0);      // 0.765 -> 0
  EXPECT_EQ(duty_to_byte(0.004), 1);      // 1.02 -> 1
  EXPECT_EQ(duty_to_byte(0.4), 102);      // 255 * 0.4 = 102.0
  EXPECT_EQ(duty_to_byte(-0.4), 102);
  EXPECT_EQ(duty_to_byte(0.999), 254);    // truncation, not rounding
  EXPECT_EQ(duty_to_byte(1.0), 255);
  EXPECT_EQ(duty_to_byte(7.0), 255);      // clamped
  EXPECT_EQ(duty_to_byte(kNaN), 0);
  EXPECT_EQ(byte_to_pwm_count(255), 4080);
  EXPECT_EQ(byte_to_pwm_count(1), 16);
  EXPECT_EQ(duty_sign(-0.2), -1);
  EXPECT_EQ(duty_sign(0.0), 0);
}

// ---- defaults == the pre-F2 formula ----------------------------------------
TEST(DutyMap, DefaultsEqualLegacyFormula)
{
  auto p = defaults();
  p.left_alpha = 0.93;
  p.right_alpha = 1.04;
  int checked = 0;
  for (double lin = -1.2; lin <= 1.2; lin += 0.05) {
    for (double ang = -2.5; ang <= 2.5; ang += 0.1) {
      const auto c = map_twist(lin, ang, p);
      int lb = 0, rb = 0;
      legacy_bytes(lin, ang, p, lb, rb);
      EXPECT_EQ(signed_byte(c.left_duty), lb) << "lin=" << lin << " ang=" << ang;
      EXPECT_EQ(signed_byte(c.right_duty), rb) << "lin=" << lin << " ang=" << ang;
      ++checked;
    }
  }
  EXPECT_GT(checked, 1000);
}

TEST(DutyMap, DefaultsEqualLegacyFormulaIdentityAlpha)
{
  const auto p = defaults();
  for (double lin = -1.0; lin <= 1.0; lin += 0.01) {
    for (double ang = -2.0; ang <= 2.0; ang += 0.05) {
      const auto c = map_twist(lin, ang, p);
      int lb = 0, rb = 0;
      legacy_bytes(lin, ang, p, lb, rb);
      ASSERT_EQ(signed_byte(c.left_duty), lb) << "lin=" << lin << " ang=" << ang;
      ASSERT_EQ(signed_byte(c.right_duty), rb) << "lin=" << lin << " ang=" << ang;
    }
  }
}

// ---- odometry helper --------------------------------------------------------
TEST(DutyMap, TwistFromWheelsRoundTrip)
{
  double lin = 0.0, ang = 0.0;
  twist_from_wheels(0.1, 0.3, 0.11, lin, ang);
  EXPECT_NEAR(lin, 0.2, 1e-12);
  EXPECT_NEAR(ang, 0.2 / 0.11, 1e-12);
}

TEST(DutyMap, OdometryTwistIsDesaturated)
{
  const auto c = map_twist(1.0, 0.0, defaults());
  EXPECT_DOUBLE_EQ(c.linear, 1.0);
  auto p = defaults();
  p.max_duty = 0.5;
  const auto d = map_twist(1.0, 1.0, p);
  EXPECT_LT(d.linear, 0.5);
  EXPECT_NEAR(d.angular / d.linear, 1.0, 1e-12);
}

// ---- PWM frequency / prescale ----------------------------------------------
TEST(PwmPrescale, DefaultMatchesLegacyPrescale)
{
  // Legacy code: floor(25e6/(4096*1600) - 1 + 0.5) = 3
  const auto r = pwm_prescale(1600.0);
  EXPECT_EQ(r.prescale, 3);
  EXPECT_TRUE(r.clamped);
  EXPECT_NEAR(r.actual_hz, 1525.88, 0.01);
}

TEST(PwmPrescale, ClampsAndNeverWraps)
{
  for (double f : {0.0, 1.0, 10.0, 24.0, 50.0, 500.0, 1526.0, 5000.0, -3.0, kNaN, kInf}) {
    const auto r = pwm_prescale(f);
    EXPECT_GE(r.prescale, 3) << f;
    EXPECT_LE(r.prescale, 255) << f;
    EXPECT_GE(r.actual_hz, 23.0) << f;
    EXPECT_LE(r.actual_hz, 1526.0) << f;
  }
  EXPECT_EQ(pwm_prescale(24.0).prescale, 253);
  EXPECT_EQ(pwm_prescale(1.0).prescale, pwm_prescale(24.0).prescale);
  EXPECT_FALSE(pwm_prescale(500.0).clamped);
}
