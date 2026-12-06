// Pure-function tests for the INA219 decode helpers (no hardware).

#include <cmath>
#include <vector>

#include "gtest/gtest.h"

#include "jetank_motor_control/ina219.hpp"

using namespace jetank_motor_control;  // NOLINT

TEST(Ina219, BusVoltsShiftsOutStatusBitsAndScalesBy4mV)
{
  // 12.5 V = 3125 LSB -> raw = 3125 << 3; low 3 bits (CNVR/OVF) are ignored.
  EXPECT_NEAR(ina219_bus_volts(3125 << 3), 12.5, 1e-9);
  EXPECT_NEAR(ina219_bus_volts((3125 << 3) | 0x7), 12.5, 1e-9);
  EXPECT_DOUBLE_EQ(ina219_bus_volts(0), 0.0);
}

TEST(Ina219, ShuntIsSignedAnd10MicrovoltPerLsb)
{
  EXPECT_NEAR(ina219_shunt_mv(100), 1.0, 1e-9);
  EXPECT_NEAR(ina219_shunt_mv(0xFF9C), -1.0, 1e-9);  // -100
  EXPECT_DOUBLE_EQ(ina219_shunt_mv(0), 0.0);
}

TEST(Ina219, PlausibilityWindowGivesNaNOutside)
{
  EXPECT_DOUBLE_EQ(plausible_pack_volts(12.3), 12.3);
  EXPECT_DOUBLE_EQ(plausible_pack_volts(6.0), 6.0);
  EXPECT_DOUBLE_EQ(plausible_pack_volts(13.5), 13.5);
  EXPECT_TRUE(std::isnan(plausible_pack_volts(5.99)));
  EXPECT_TRUE(std::isnan(plausible_pack_volts(13.51)));
  EXPECT_TRUE(std::isnan(plausible_pack_volts(0.0)));
  EXPECT_TRUE(std::isnan(plausible_pack_volts(std::nan(""))));
  EXPECT_TRUE(std::isnan(plausible_pack_volts(INFINITY)));
}

TEST(Ina219, MedianIgnoresNonFiniteSamples)
{
  EXPECT_DOUBLE_EQ(median_finite({12.0, 12.4, 12.2}), 12.2);
  EXPECT_DOUBLE_EQ(median_finite({12.0, 12.4}), 12.2);
  EXPECT_DOUBLE_EQ(median_finite({12.0, std::nan(""), 12.4, 99.0, 12.1}), 12.25);
  EXPECT_TRUE(std::isnan(median_finite({})));
  EXPECT_TRUE(std::isnan(median_finite({std::nan(""), std::nan("")})));
}

TEST(Ina219, CurrentFromShunt)
{
  EXPECT_NEAR(ina219_current_a(1.0, 0.1), 0.01, 1e-12);
  EXPECT_NEAR(ina219_current_a(-0.12, 0.1), -0.0012, 1e-12);
  EXPECT_TRUE(std::isnan(ina219_current_a(std::nan(""), 0.1)));
  EXPECT_TRUE(std::isnan(ina219_current_a(1.0, std::nan(""))));
  EXPECT_TRUE(std::isnan(ina219_current_a(1.0, 0.0)));
  EXPECT_TRUE(std::isnan(ina219_current_a(1.0, -0.1)));
}

TEST(Ina219, ClassifyCharge)
{
  EXPECT_EQ(classify_charge(1.0, 0, 0.05), ChargeState::kUnknown);
  EXPECT_EQ(classify_charge(1.0, 1, 0.05), ChargeState::kCharging);
  EXPECT_EQ(classify_charge(-1.0, 1, 0.05), ChargeState::kDischarging);
  EXPECT_EQ(classify_charge(1.0, -1, 0.05), ChargeState::kDischarging);
  EXPECT_EQ(classify_charge(-1.0, -1, 0.05), ChargeState::kCharging);
  EXPECT_EQ(classify_charge(0.05, 1, 0.05), ChargeState::kUnknown);
  EXPECT_EQ(classify_charge(-0.05, 1, 0.05), ChargeState::kUnknown);
  EXPECT_EQ(classify_charge(0.01, 1, 0.0), ChargeState::kCharging);
  EXPECT_EQ(classify_charge(0.0, 1, 0.0), ChargeState::kUnknown);
  EXPECT_EQ(classify_charge(std::nan(""), 1, 0.05), ChargeState::kUnknown);
  EXPECT_EQ(classify_charge(1.0, 1, std::nan("")), ChargeState::kUnknown);
  EXPECT_EQ(classify_charge(1.0, 1, -0.05), ChargeState::kUnknown);
}

TEST(Ina219, ChargeDebounce)
{
  const ChargeState C = ChargeState::kCharging;
  const ChargeState D = ChargeState::kDischarging;
  const ChargeState U = ChargeState::kUnknown;
  ChargeDebounce a;
  EXPECT_EQ(a.out, U);
  EXPECT_EQ(a.update(C), U);
  EXPECT_EQ(a.update(C), U);
  EXPECT_EQ(a.update(C), C);

  ChargeDebounce b;
  for (ChargeState s : {C, C, D, C, C}) {
    EXPECT_EQ(b.update(s), U);
  }

  ChargeDebounce c;
  c.update(C);
  c.update(C);
  c.update(C);
  EXPECT_EQ(c.update(U), C);
  EXPECT_EQ(c.update(U), C);
  EXPECT_EQ(c.update(U), U);
}
