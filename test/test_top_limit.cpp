// Unit tests for the lift's top limit after calibration: the smaller of the
// stroke and the configured maximum position.

#include <limits>

#include <gtest/gtest.h>

#include "cubemars_hardware/can_utilities.hpp"

using cubemars_hardware::clamp_position_to_top;
using cubemars_hardware::effective_top_limit;

TEST(EffectiveTopLimit, MaxPositionBelowTheStroke)
{
  EXPECT_DOUBLE_EQ(effective_top_limit(0.08, 0.06), 0.06);
}

TEST(EffectiveTopLimit, MaxPositionAboveTheStroke)
{
  EXPECT_DOUBLE_EQ(effective_top_limit(0.08, 0.10), 0.08);
  EXPECT_DOUBLE_EQ(effective_top_limit(0.08, 0.08), 0.08);
}

TEST(EffectiveTopLimit, MissingMaxPositionKeepsTheStroke)
{
  EXPECT_DOUBLE_EQ(effective_top_limit(0.08, 0.0), 0.08);
  EXPECT_DOUBLE_EQ(effective_top_limit(0.08, -0.01), 0.08);
  EXPECT_DOUBLE_EQ(
    effective_top_limit(0.08, std::numeric_limits<double>::quiet_NaN()), 0.08);
  EXPECT_DOUBLE_EQ(
    effective_top_limit(0.08, std::numeric_limits<double>::infinity()), 0.08);
}

TEST(ClampPositionToTop, CommandAboveTheTopIsCapped)
{
  EXPECT_DOUBLE_EQ(clamp_position_to_top(0.075, 0.06, true), 0.06);
}

TEST(ClampPositionToTop, CommandWithinTheLimitsPasses)
{
  EXPECT_DOUBLE_EQ(clamp_position_to_top(0.04, 0.06, true), 0.04);
  EXPECT_DOUBLE_EQ(clamp_position_to_top(0.06, 0.06, true), 0.06);
}

TEST(ClampPositionToTop, UncalibratedOrNoTopPasses)
{
  EXPECT_DOUBLE_EQ(clamp_position_to_top(0.075, 0.06, false), 0.075);
  EXPECT_DOUBLE_EQ(clamp_position_to_top(0.075, 0.0, true), 0.075);
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
