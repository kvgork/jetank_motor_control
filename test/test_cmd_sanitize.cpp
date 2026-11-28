// Pure-function tests for cmd_vel sanitising (NaN must never become full speed).

#include <limits>

#include "gtest/gtest.h"

#include "jetank_motor_control/cmd_sanitize.hpp"

using jetank_motor_control::sanitize_cmd;

namespace
{
const double kNaN = std::numeric_limits<double>::quiet_NaN();
const double kInf = std::numeric_limits<double>::infinity();

void expectInvalid(double lin, double ang)
{
  const auto c = sanitize_cmd(lin, ang);
  EXPECT_FALSE(c.valid);
  EXPECT_EQ(c.linear, 0.0);
  EXPECT_EQ(c.angular, 0.0);
}
}  // namespace

TEST(CmdSanitize, NaNLinear) {
  expectInvalid(kNaN, 0.5);
}
TEST(CmdSanitize, NaNAngular) {
  expectInvalid(0.5, kNaN);
}
TEST(CmdSanitize, PosInfLinear) {
  expectInvalid(kInf, 0.0);
}
TEST(CmdSanitize, NegInfLinear) {
  expectInvalid(-kInf, 0.0);
}
TEST(CmdSanitize, PosInfAngular) {
  expectInvalid(0.0, kInf);
}
TEST(CmdSanitize, NegInfAngular) {
  expectInvalid(0.0, -kInf);
}
TEST(CmdSanitize, BothNaN) {
  expectInvalid(kNaN, kNaN);
}

TEST(CmdSanitize, FinitePassThrough)
{
  const auto c = sanitize_cmd(0.4, -1.5);
  EXPECT_TRUE(c.valid);
  EXPECT_DOUBLE_EQ(c.linear, 0.4);
  EXPECT_DOUBLE_EQ(c.angular, -1.5);
}

TEST(CmdSanitize, ZeroIsValid)
{
  const auto c = sanitize_cmd(0.0, 0.0);
  EXPECT_TRUE(c.valid);
}
