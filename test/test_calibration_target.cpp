// Unit tests for where midpoint calibration finishes: the bottom with
// calibration_return "zero"; with "stored", the stored lift position when
// usable, the bottom otherwise.

#include <limits>

#include <chrono>
#include <cmath>

#include <gtest/gtest.h>

#include "cubemars_hardware/can_utilities.hpp"

using cubemars_hardware::calibration_return_target;
using cubemars_hardware::CalibrationConfig;
using cubemars_hardware::CalibrationReturn;
using cubemars_hardware::parse_calibration_return;
using cubemars_hardware::command_hold_action;
using cubemars_hardware::HoldAction;
using cubemars_hardware::settled_at;
using cubemars_hardware::sensor_rereference;
using cubemars_hardware::next_seek_setpoint;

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

TEST(CalibrationReturnTarget, ZeroModeFinishesAtTheBottom)
{
  EXPECT_DOUBLE_EQ(calibration_return_target(CalibrationReturn::ZERO, 0.25, 0.5), 0.0);
  EXPECT_DOUBLE_EQ(
    calibration_return_target(
      CalibrationReturn::ZERO, std::numeric_limits<double>::quiet_NaN(), 0.5), 0.0);
}

TEST(CalibrationReturnTarget, StoredModeFinishesAtTheUsableStoredPosition)
{
  EXPECT_DOUBLE_EQ(calibration_return_target(CalibrationReturn::STORED, 0.25, 0.5), 0.25);
  EXPECT_DOUBLE_EQ(calibration_return_target(CalibrationReturn::STORED, 0.51, 0.5), 0.0);
}

TEST(CalibrationReturn, DefaultsToZero)
{
  EXPECT_EQ(CalibrationConfig{}.return_to, CalibrationReturn::ZERO);
}

TEST(CalibrationReturn, ParsesKnownValues)
{
  CalibrationReturn r = CalibrationReturn::STORED;
  EXPECT_TRUE(parse_calibration_return("zero", r));
  EXPECT_EQ(r, CalibrationReturn::ZERO);
  EXPECT_TRUE(parse_calibration_return("stored", r));
  EXPECT_EQ(r, CalibrationReturn::STORED);
}

TEST(CalibrationReturn, RejectsUnknownValuesAndKeepsTheCurrentOne)
{
  CalibrationReturn r = CalibrationReturn::STORED;
  EXPECT_FALSE(parse_calibration_return("", r));
  EXPECT_FALSE(parse_calibration_return("Zero", r));
  EXPECT_FALSE(parse_calibration_return("top", r));
  EXPECT_EQ(r, CalibrationReturn::STORED);
}

// --- Hold on the controller's command after a calibration or lowering

namespace
{
constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();
constexpr double kTol = 0.005;

// command_hold_action with a held command that does not outlive the call.
HoldAction act(double command, double held, double target, double tol)
{
  return command_hold_action(command, held, target, tol);
}
}  // namespace

TEST(CommandHold, StaleCommandKeepsTheHold)
{
  // Lowered to 0 while the controller still holds the previous height 0.4.
  EXPECT_EQ(act(0.4, 0.4, 0.0, kTol), HoldAction::KEEP);
}

TEST(CommandHold, NewCommandReleasesTheHold)
{
  EXPECT_EQ(act(0.3, 0.4, 0.0, kTol), HoldAction::RELEASE);
}

TEST(CommandHold, CommandAtTheTargetSnapsToIt)
{
  // Re-seeded exactly to the target, or the stale command already equals it.
  EXPECT_EQ(act(0.0, 0.4, 0.0, kTol), HoldAction::SNAP);
  EXPECT_EQ(act(0.25, 0.25, 0.25, kTol), HoldAction::SNAP);
  EXPECT_EQ(act(0.252, 0.4, 0.25, kTol), HoldAction::SNAP);
}

TEST(CommandHold, NearMissReseedDoesNotParkShortOfTheTarget)
{
  // Regression: lowering ended while the lift was still 0.4 mm above 0 and
  // motion control re-seeded to that reading. The hold must keep 0, not 0.0004.
  EXPECT_EQ(act(0.0004, 0.3, 0.0, 0.0005), HoldAction::SNAP);
  EXPECT_EQ(act(0.0006, 0.3, 0.0, 0.0005), HoldAction::RELEASE);
}

TEST(CommandHold, StaleValueAfterASnapReleasesTheHold)
{
  // Regression (Series-BLAQ, 2026-12-11): the controller commanded 0 before the
  // calibration, which finished at the stored height 0.04. Motion control
  // re-seeded to 0.0402 (SNAP), then commanded 0: that is a real request.
  double held = 0.0;
  EXPECT_EQ(command_hold_action(0.0, held, 0.04, 0.0005), HoldAction::KEEP);
  EXPECT_EQ(command_hold_action(0.0402, held, 0.04, 0.0005), HoldAction::SNAP);
  EXPECT_TRUE(std::isnan(held));
  EXPECT_EQ(command_hold_action(0.0, held, 0.04, 0.0005), HoldAction::RELEASE);
}

TEST(CommandHold, NoCommandKeepsTheHold)
{
  EXPECT_EQ(act(kNaN, 0.4, 0.0, kTol), HoldAction::KEEP);
  EXPECT_EQ(act(kNaN, kNaN, 0.0, kTol), HoldAction::KEEP);
}

TEST(CommandHold, FirstCommandAfterNoneReleasesTheHold)
{
  EXPECT_EQ(act(0.4, kNaN, 0.0, kTol), HoldAction::RELEASE);
}

TEST(CommandHold, UnknownTargetOnlyReleasesOnChange)
{
  EXPECT_EQ(act(0.4, 0.4, kNaN, kTol), HoldAction::KEEP);
  EXPECT_EQ(act(0.1, 0.4, kNaN, kTol), HoldAction::RELEASE);
}

// --- Arrival only once the joint has stopped at its target

namespace
{
using Clock = std::chrono::steady_clock;
using std::chrono::milliseconds;
}  // namespace

TEST(SettledAt, NeedsTheSettleTimeInsideTheTolerance)
{
  const auto t0 = Clock::now();
  Clock::time_point since{};
  EXPECT_FALSE(settled_at(0.0002, 0.0, 0.0, 0.0005, t0, since, milliseconds(100)));
  EXPECT_FALSE(settled_at(0.0001, 0.0, 0.0, 0.0005, t0 + milliseconds(50), since, milliseconds(100)));
  EXPECT_TRUE(settled_at(0.0001, 0.0, 0.0, 0.0005, t0 + milliseconds(100), since, milliseconds(100)));
}

TEST(SettledAt, StillMovingDoesNotCount)
{
  // Regression: within tolerance on the way down, still moving at 2 mm/s.
  const auto t0 = Clock::now();
  Clock::time_point since{};
  EXPECT_FALSE(settled_at(0.0004, -0.002, 0.0, 0.0005, t0, since, milliseconds(0)));
  EXPECT_EQ(since.time_since_epoch().count(), 0);
}

TEST(SettledAt, LeavingTheToleranceRestartsTheSettleTime)
{
  const auto t0 = Clock::now();
  Clock::time_point since{};
  settled_at(0.0, 0.0, 0.0, 0.0005, t0, since, milliseconds(100));
  EXPECT_FALSE(settled_at(0.001, 0.0, 0.0, 0.0005, t0 + milliseconds(80), since, milliseconds(100)));
  EXPECT_FALSE(settled_at(0.0, 0.0, 0.0, 0.0005, t0 + milliseconds(120), since, milliseconds(100)));
  EXPECT_TRUE(settled_at(0.0, 0.0, 0.0, 0.0005, t0 + milliseconds(220), since, milliseconds(100)));
}

TEST(SettledAt, NanPositionNeverSettles)
{
  Clock::time_point since{};
  EXPECT_FALSE(settled_at(kNaN, 0.0, 0.0, 0.0005, Clock::now(), since, milliseconds(0)));
}

// --- Lowering confirms the bottom with the sensor

TEST(SensorRereference, EdgeReadsTheMarginAfterCorrection)
{
  // Sensor activated at 0.8 mm while 0 should lie 0.5 mm below it: shift 0.3 mm.
  const double c = sensor_rereference(0.0008, 0.0005, 0.0035);
  EXPECT_NEAR(c, 0.0003, 1e-12);
  EXPECT_NEAR(0.0008 - c, 0.0005, 1e-12);
  // Found while searching below 0.
  EXPECT_NEAR(sensor_rereference(-0.001, 0.0005, 0.0035), -0.0015, 1e-12);
}

TEST(SensorRereference, LargeOrUnknownCorrectionIsRefused)
{
  EXPECT_TRUE(std::isnan(sensor_rereference(0.02, 0.0005, 0.0035)));
  EXPECT_TRUE(std::isnan(sensor_rereference(kNaN, 0.0005, 0.0035)));
}

TEST(SeekSetpoint, StepsDownToTheDistanceThenStops)
{
  double sp = 0.0;
  int steps = 0;
  for (double next = next_seek_setpoint(sp, 0.0002, 0.003); !std::isnan(next);
    next = next_seek_setpoint(sp, 0.0002, 0.003))
  {
    sp = next;
    ++steps;
  }
  EXPECT_EQ(steps, 15);
  EXPECT_NEAR(sp, -0.003, 1e-9);
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
