// Unit tests for where midpoint calibration finishes: the stored lift
// position when usable, the bottom otherwise.

#include <limits>

#include <gtest/gtest.h>

#include "cubemars_hardware/can_utilities.hpp"

using cubemars_hardware::calibration_return_target;
using cubemars_hardware::command_hold_action;
using cubemars_hardware::HoldAction;

TEST(CalibrationReturnTarget, UsesStoredPositionWithinRange)
{
  EXPECT_DOUBLE_EQ(calibration_return_target(0.25, 0.5), 0.25);
  EXPECT_DOUBLE_EQ(calibration_return_target(0.0, 0.5), 0.0);   // bottom edge
  EXPECT_DOUBLE_EQ(calibration_return_target(0.5, 0.5), 0.5);   // top edge
}

TEST(CalibrationReturnTarget, FallsBackToBottomWhenOutOfRange)
{
  EXPECT_DOUBLE_EQ(calibration_return_target(-0.01, 0.5), 0.0);
  EXPECT_DOUBLE_EQ(calibration_return_target(0.51, 0.5), 0.0);
}

TEST(CalibrationReturnTarget, FallsBackToBottomAboveATopLimitBelowTheStroke)
{
  // Stroke 0.08, max_position 0.06: a stored 0.075 is within the stroke but
  // above the top limit, so calibration finishes at the bottom.
  const double top = cubemars_hardware::effective_top_limit(0.08, 0.06);
  EXPECT_DOUBLE_EQ(calibration_return_target(0.075, top), 0.0);
  EXPECT_DOUBLE_EQ(calibration_return_target(0.04, top), 0.04);
}

TEST(CalibrationReturnTarget, FallsBackToBottomWhenNotFinite)
{
  EXPECT_DOUBLE_EQ(
    calibration_return_target(std::numeric_limits<double>::quiet_NaN(), 0.5), 0.0);
  EXPECT_DOUBLE_EQ(
    calibration_return_target(std::numeric_limits<double>::infinity(), 0.5), 0.0);
}

// --- Hold on the controller's command after a calibration or lowering

namespace
{
constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();
constexpr double kTol = 0.005;
}  // namespace

TEST(CommandHold, StaleCommandKeepsTheHold)
{
  // Lowered to 0 while the controller still holds the previous height 0.4.
  EXPECT_EQ(command_hold_action(0.4, 0.4, 0.0, kTol), HoldAction::KEEP);
}

TEST(CommandHold, NewCommandReleasesTheHold)
{
  EXPECT_EQ(command_hold_action(0.3, 0.4, 0.0, kTol), HoldAction::RELEASE);
}

TEST(CommandHold, CommandAtTheTargetSnapsToIt)
{
  // Re-seeded exactly to the target, or the stale command already equals it.
  EXPECT_EQ(command_hold_action(0.0, 0.4, 0.0, kTol), HoldAction::SNAP);
  EXPECT_EQ(command_hold_action(0.25, 0.25, 0.25, kTol), HoldAction::SNAP);
  EXPECT_EQ(command_hold_action(0.252, 0.4, 0.25, kTol), HoldAction::SNAP);
}

TEST(CommandHold, NearMissReseedDoesNotParkShortOfTheTarget)
{
  // Regression: lowering ended while the lift was still 0.4 mm above 0 and
  // motion control re-seeded to that reading. The hold must keep 0, not 0.0004.
  EXPECT_EQ(command_hold_action(0.0004, 0.3, 0.0, 0.0005), HoldAction::SNAP);
  EXPECT_EQ(command_hold_action(0.0006, 0.3, 0.0, 0.0005), HoldAction::RELEASE);
}

TEST(CommandHold, NoCommandKeepsTheHold)
{
  EXPECT_EQ(command_hold_action(kNaN, 0.4, 0.0, kTol), HoldAction::KEEP);
  EXPECT_EQ(command_hold_action(kNaN, kNaN, 0.0, kTol), HoldAction::KEEP);
}

TEST(CommandHold, FirstCommandAfterNoneReleasesTheHold)
{
  EXPECT_EQ(command_hold_action(0.4, kNaN, 0.0, kTol), HoldAction::RELEASE);
}

TEST(CommandHold, UnknownTargetOnlyReleasesOnChange)
{
  EXPECT_EQ(command_hold_action(0.4, 0.4, kNaN, kTol), HoldAction::KEEP);
  EXPECT_EQ(command_hold_action(0.1, 0.4, kNaN, kTol), HoldAction::RELEASE);
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
