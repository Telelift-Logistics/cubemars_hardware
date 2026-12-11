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
using cubemars_hardware::LimitDebounce;
using cubemars_hardware::latch_limit_floor;
using cubemars_hardware::clamp_position_at_lower_limit;
using cubemars_hardware::clamp_downward_at_lower_limit;
using cubemars_hardware::lower_limit_floor;
using cubemars_hardware::calibration_offset;
using cubemars_hardware::sensor_edge_above_origin;

// --- Debounced tracking (spec: "Debounced live lower-limit sensor state tracking")

TEST(LimitDebounce, AssertsOnlyAfterConsecutiveActiveFrames)
{
  LimitDebounce d;
  EXPECT_FALSE(limit_debounce_update(d, 2, 3, true));   // 1st active: not yet
  EXPECT_TRUE(limit_debounce_update(d, 2, 3, true));    // 2nd active: asserted
  EXPECT_TRUE(limit_debounce_update(d, 2, 3, true));    // stays asserted
}

TEST(LimitDebounce, TransientSpikeBelowThresholdIsIgnored)
{
  LimitDebounce d;
  EXPECT_FALSE(limit_debounce_update(d, 3, 3, true));   // spike, 1 of 3
  EXPECT_FALSE(limit_debounce_update(d, 3, 3, true));   // spike, 2 of 3
  EXPECT_FALSE(limit_debounce_update(d, 3, 3, false));  // clears before threshold
  EXPECT_EQ(d.active, 0);                               // count reset
}

TEST(LimitDebounce, ReleasesOnlyAfterConsecutiveInactiveFrames)
{
  LimitDebounce d;
  limit_debounce_update(d, 2, 3, true);
  ASSERT_TRUE(limit_debounce_update(d, 2, 3, true));    // asserted
  EXPECT_TRUE(limit_debounce_update(d, 2, 3, false));   // edge chatter: held
  EXPECT_TRUE(limit_debounce_update(d, 2, 3, true));    // active again: count reset
  EXPECT_TRUE(limit_debounce_update(d, 2, 3, false));
  EXPECT_TRUE(limit_debounce_update(d, 2, 3, false));
  EXPECT_FALSE(limit_debounce_update(d, 2, 3, false));  // 3rd inactive: released
  EXPECT_FALSE(limit_debounce_update(d, 2, 3, true));   // must re-debounce
}

TEST(LimitDebounce, FramesOneDisablesDebounce)
{
  LimitDebounce d;
  EXPECT_TRUE(limit_debounce_update(d, 1, 1, true));    // asserts on first active
  EXPECT_FALSE(limit_debounce_update(d, 1, 1, false));  // releases on first inactive
}

TEST(LimitFloor, LatchedWhereTheLimitAsserted)
{
  double latched = std::numeric_limits<double>::quiet_NaN();
  EXPECT_TRUE(std::isnan(latch_limit_floor(latched, false, 0.010)));
  EXPECT_DOUBLE_EQ(latch_limit_floor(latched, true, 0.004), 0.004);  // asserts here
  EXPECT_DOUBLE_EQ(latch_limit_floor(latched, true, 0.003), 0.004);  // lift decelerating
  EXPECT_TRUE(std::isnan(latch_limit_floor(latched, false, 0.003)));  // released
  EXPECT_DOUBLE_EQ(latch_limit_floor(latched, true, 0.002), 0.002);  // re-latched
}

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
constexpr double kNaNEdge = std::numeric_limits<double>::quiet_NaN();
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

TEST(SensorEdge, ZeroLiesTheMarginBelowTheEdgeNotTheRestPosition)
{
  // Regression (Series-BLAQ, 2026-12-11): the lift coasted 0.3 mm past the
  // sensor edge before the origin was set, so the sensor activated at 0.8 mm
  // instead of 0.5 mm. Referenced to the edge, the edge reads the margin.
  for (const double dir_up : {1.0, -1.0}) {
    const double origin_raw = dir_up * -0.0100;
    const double edge_raw = dir_up * -0.0097;  // 0.3 mm above the origin
    const double e = sensor_edge_above_origin(edge_raw, origin_raw, dir_up, 0.003);
    EXPECT_NEAR(e, 0.0003, 1e-12);
    const double mid_raw = dir_up * 0.0396;
    const double off = calibration_offset(mid_raw, dir_up, 0.0005 - e);
    // The edge sits 0.3 mm above the bottom origin (raw -mid_raw after re-zeroing).
    EXPECT_NEAR(reported(-mid_raw + dir_up * e, off, dir_up), 0.0005, 1e-12);
  }
}

TEST(SensorEdge, UnknownOrImplausibleEdgeIsBounded)
{
  EXPECT_DOUBLE_EQ(sensor_edge_above_origin(kNaNEdge, 0.0, 1.0, 0.003), 0.0);
  EXPECT_DOUBLE_EQ(sensor_edge_above_origin(-0.001, 0.0, 1.0, 0.003), 0.0);  // below the origin
  EXPECT_DOUBLE_EQ(sensor_edge_above_origin(0.02, 0.0, 1.0, 0.003), 0.003);  // capped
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
