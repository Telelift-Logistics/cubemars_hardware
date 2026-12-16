// Unit tests for the motion direction helpers behind
// MotorCommand::motion_direction. The read() integration (velocity in the
// raw motor frame turned into the reported frame with mount_dir) requires a
// live ros2_control executor and CAN bus and is exercised on hardware.

#include <limits>

#include <gtest/gtest.h>

#include "cubemars_hardware/can_utilities.hpp"

using cubemars_hardware::MotionDirection;
using cubemars_hardware::MotionDirectionFilter;
using cubemars_hardware::direction_from_speed;
using cubemars_hardware::motion_direction_update;

constexpr MotionDirection STOPPED = MotionDirection::DIRECTION_STOPPED;
constexpr MotionDirection UP = MotionDirection::DIRECTION_UP;
constexpr MotionDirection DOWN = MotionDirection::DIRECTION_DOWN;

// --- Single reading

TEST(DirectionFromSpeed, AboveThresholdIsUpOrDown)
{
  EXPECT_EQ(direction_from_speed(0.002, 0.001), UP);
  EXPECT_EQ(direction_from_speed(-0.002, 0.001), DOWN);
}

TEST(DirectionFromSpeed, WithinThresholdIsStopped)
{
  EXPECT_EQ(direction_from_speed(0.0, 0.001), STOPPED);
  EXPECT_EQ(direction_from_speed(0.001, 0.001), STOPPED);
  EXPECT_EQ(direction_from_speed(-0.001, 0.001), STOPPED);
  EXPECT_EQ(direction_from_speed(0.0005, 0.001), STOPPED);
}

TEST(DirectionFromSpeed, NanIsStopped)
{
  EXPECT_EQ(direction_from_speed(std::numeric_limits<double>::quiet_NaN(), 0.001),
            STOPPED);
}

TEST(DirectionFromSpeed, ZeroThresholdCountsAnyMotion)
{
  EXPECT_EQ(direction_from_speed(1e-9, 0.0), UP);
  EXPECT_EQ(direction_from_speed(-1e-9, 0.0), DOWN);
  EXPECT_EQ(direction_from_speed(0.0, 0.0), STOPPED);
}

// --- Debounce

TEST(MotionDirectionDebounce, StartsStopped)
{
  MotionDirectionFilter filter;
  EXPECT_EQ(filter.reported, STOPPED);
  EXPECT_EQ(motion_direction_update(filter, 3, STOPPED),
            STOPPED);
}

TEST(MotionDirectionDebounce, ChangesOnlyAfterConsecutiveReadings)
{
  MotionDirectionFilter filter;
  EXPECT_EQ(motion_direction_update(filter, 3, UP), STOPPED);
  EXPECT_EQ(motion_direction_update(filter, 3, UP), STOPPED);
  EXPECT_EQ(motion_direction_update(filter, 3, UP), UP);
  EXPECT_EQ(motion_direction_update(filter, 3, UP), UP);
}

TEST(MotionDirectionDebounce, StopIsDebouncedToo)
{
  MotionDirectionFilter filter;
  for (int k = 0; k < 2; ++k) motion_direction_update(filter, 2, DOWN);
  ASSERT_EQ(filter.reported, DOWN);
  EXPECT_EQ(motion_direction_update(filter, 2, STOPPED), DOWN);
  EXPECT_EQ(motion_direction_update(filter, 2, STOPPED),
            STOPPED);
}

TEST(MotionDirectionDebounce, SpikeIsIgnoredAndCountRestarts)
{
  MotionDirectionFilter filter;
  motion_direction_update(filter, 3, UP);
  motion_direction_update(filter, 3, UP);
  // Back to the reported direction before the threshold: the spike is dropped.
  EXPECT_EQ(motion_direction_update(filter, 3, STOPPED),
            STOPPED);
  EXPECT_EQ(filter.count, 0);
  // A new run needs the full count again.
  EXPECT_EQ(motion_direction_update(filter, 3, UP), STOPPED);
  EXPECT_EQ(motion_direction_update(filter, 3, UP), STOPPED);
  EXPECT_EQ(motion_direction_update(filter, 3, UP), UP);
}

TEST(MotionDirectionDebounce, AlternatingCandidatesRestartTheCount)
{
  MotionDirectionFilter filter;
  motion_direction_update(filter, 2, UP);
  // A different new direction restarts the count instead of completing it.
  EXPECT_EQ(motion_direction_update(filter, 2, DOWN), STOPPED);
  EXPECT_EQ(motion_direction_update(filter, 2, DOWN), DOWN);
}

TEST(MotionDirectionDebounce, ReversalSwitchesDirectly)
{
  MotionDirectionFilter filter;
  for (int k = 0; k < 2; ++k) motion_direction_update(filter, 2, UP);
  ASSERT_EQ(filter.reported, UP);
  EXPECT_EQ(motion_direction_update(filter, 2, DOWN), UP);
  EXPECT_EQ(motion_direction_update(filter, 2, DOWN), DOWN);
}

TEST(MotionDirectionDebounce, OneFrameDisablesDebounce)
{
  MotionDirectionFilter filter;
  EXPECT_EQ(motion_direction_update(filter, 1, UP), UP);
  EXPECT_EQ(motion_direction_update(filter, 1, STOPPED),
            STOPPED);
  EXPECT_EQ(motion_direction_update(filter, 1, DOWN), DOWN);
}
