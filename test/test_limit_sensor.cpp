// Unit tests for the lower-limit sensor decision helpers.
// These cover the pure logic behind the "limit-sensor" capability
// (debounced tracking and the protective downward stop). The full
// read()/write() integration path requires a live ros2_control executor and
// CAN bus and is exercised on hardware, not here.

#include <cmath>
#include <limits>

#include <gtest/gtest.h>

#include "cubemars_hardware/can_utilities.hpp"

using cubemars_hardware::limit_debounce_update;
using cubemars_hardware::clamp_position_at_lower_limit;
using cubemars_hardware::clamp_downward_at_lower_limit;
using cubemars_hardware::lower_limit_floor;
using cubemars_hardware::calibration_offset;

// --- Debounced tracking (spec: "Debounced live lower-limit sensor state tracking")

TEST(LimitDebounce, AssertsOnlyAfterConsecutiveActiveFrames)
{
  int count = 0;
  EXPECT_FALSE(limit_debounce_update(count, 2, true));   // 1st active: not yet
  EXPECT_TRUE(limit_debounce_update(count, 2, true));    // 2nd active: asserted
  EXPECT_TRUE(limit_debounce_update(count, 2, true));    // stays asserted
}

TEST(LimitDebounce, TransientSpikeBelowThresholdIsIgnored)
{
  int count = 0;
  EXPECT_FALSE(limit_debounce_update(count, 3, true));   // spike, 1 of 3
  EXPECT_FALSE(limit_debounce_update(count, 3, true));   // spike, 2 of 3
  EXPECT_FALSE(limit_debounce_update(count, 3, false));  // clears before threshold
  EXPECT_EQ(count, 0);                                   // count reset
}

TEST(LimitDebounce, ClearsImmediatelyAndResetsCount)
{
  int count = 0;
  limit_debounce_update(count, 2, true);
  ASSERT_TRUE(limit_debounce_update(count, 2, true));    // asserted
  EXPECT_FALSE(limit_debounce_update(count, 2, false));  // single inactive clears
  EXPECT_EQ(count, 0);
  EXPECT_FALSE(limit_debounce_update(count, 2, true));   // must re-debounce from 0
}

TEST(LimitDebounce, FramesOneDisablesDebounce)
{
  int count = 0;
  EXPECT_TRUE(limit_debounce_update(count, 1, true));    // asserts on first active
}

// --- Protective downward stop, position (spec: "Protective downward stop...")

TEST(LimitPositionClamp, BlocksCommandBelowCurrentWhenAtLimit)
{
  // Commanded 0.10 below current 0.50 while at the limit -> held at current.
  EXPECT_DOUBLE_EQ(clamp_position_at_lower_limit(0.10, 0.50, true), 0.50);
}

TEST(LimitPositionClamp, AllowsAwayFromLimitCommand)
{
  // Commanded above current (moving up/away) passes through.
  EXPECT_DOUBLE_EQ(clamp_position_at_lower_limit(0.80, 0.50, true), 0.80);
}

TEST(LimitPositionClamp, NoClampWhenNotAtLimit)
{
  EXPECT_DOUBLE_EQ(clamp_position_at_lower_limit(0.10, 0.50, false), 0.10);
}

TEST(LimitPositionClamp, NanCurrentLeavesCommandUnchanged)
{
  const double nan = std::numeric_limits<double>::quiet_NaN();
  EXPECT_DOUBLE_EQ(clamp_position_at_lower_limit(0.10, nan, true), 0.10);
}

// --- Protective downward stop, velocity / effort sign-clamp

TEST(LimitDownwardClamp, BlocksNegativeWhenAtLimit)
{
  EXPECT_DOUBLE_EQ(clamp_downward_at_lower_limit(-2.5, true), 0.0);   // downward blocked
}

TEST(LimitDownwardClamp, AllowsPositiveWhenAtLimit)
{
  EXPECT_DOUBLE_EQ(clamp_downward_at_lower_limit(2.5, true), 2.5);    // away-from-limit passes
}

TEST(LimitDownwardClamp, NoClampWhenNotAtLimit)
{
  EXPECT_DOUBLE_EQ(clamp_downward_at_lower_limit(-2.5, false), -2.5); // fallback: unchanged
}

TEST(LimitDownwardClamp, ZeroPassesThrough)
{
  EXPECT_DOUBLE_EQ(clamp_downward_at_lower_limit(0.0, true), 0.0);
}

// --- Calibrated 0 lies bottom_margin below the sensor edge

TEST(LowerLimitFloor, CalibratedJointMayReachZeroInsideTheSensor)
{
  // Sensor active at 0.4 mm: a calibrated joint may still go down to 0.
  EXPECT_DOUBLE_EQ(clamp_position_at_lower_limit(0.0, lower_limit_floor(0.0004, true), true), 0.0);
  // But never below its current position when that is already below 0.
  EXPECT_DOUBLE_EQ(clamp_position_at_lower_limit(-0.01, lower_limit_floor(-0.0002, true), true),
                   -0.0002);
}

TEST(LowerLimitFloor, UncalibratedJointStopsAtTheSensor)
{
  EXPECT_DOUBLE_EQ(clamp_position_at_lower_limit(0.0, lower_limit_floor(0.0004, false), true),
                   0.0004);
}

namespace
{
// reported = (raw - offset) * dir_up
double reported(double raw, double offset, double dir_up) {return (raw - offset) * dir_up;}
}  // namespace

TEST(CalibrationOffset, MeasuredMidpointPutsZeroMarginBelowTheSensorEdge)
{
  for (const double dir_up : {1.0, -1.0}) {
    // Re-zeroed 0.4 mm short of the nominal 40 mm midpoint.
    const double mid_raw = dir_up * 0.0396;
    const double off = calibration_offset(mid_raw, dir_up, 0.0005);
    // The bottom origin (sensor edge) is at raw -mid_raw after re-zeroing.
    EXPECT_NEAR(reported(-mid_raw, off, dir_up), 0.0005, 1e-12);
    // The midpoint itself reads its true height above 0.
    EXPECT_NEAR(reported(0.0, off, dir_up), 0.0396 + 0.0005, 1e-12);
  }
}

TEST(CalibrationOffset, BottomOnlyStrategy)
{
  const double off = calibration_offset(0.0, -1.0, 0.0005);
  EXPECT_NEAR(reported(0.0, off, -1.0), 0.0005, 1e-12);
  EXPECT_DOUBLE_EQ(calibration_offset(0.0, 1.0, 0.0), 0.0);
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
