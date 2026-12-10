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

// --- Single reading

TEST(DirectionFromSpeed, AboveThresholdIsUpOrDown)
{
  EXPECT_EQ(direction_from_speed(0.002, 0.001), MotionDirection::UP);
  EXPECT_EQ(direction_from_speed(-0.002, 0.001), MotionDirection::DOWN);
}

TEST(DirectionFromSpeed, WithinThresholdIsStopped)
{
  EXPECT_EQ(direction_from_speed(0.0, 0.001), MotionDirection::STOPPED);
  EXPECT_EQ(direction_from_speed(0.001, 0.001), MotionDirection::STOPPED);
  EXPECT_EQ(direction_from_speed(-0.001, 0.001), MotionDirection::STOPPED);
  EXPECT_EQ(direction_from_speed(0.0005, 0.001), MotionDirection::STOPPED);
}

TEST(DirectionFromSpeed, NanIsStopped)
{
  EXPECT_EQ(direction_from_speed(std::numeric_limits<double>::quiet_NaN(), 0.001),
            MotionDirection::STOPPED);
}

TEST(DirectionFromSpeed, ZeroThresholdCountsAnyMotion)
{
  EXPECT_EQ(direction_from_speed(1e-9, 0.0), MotionDirection::UP);
  EXPECT_EQ(direction_from_speed(-1e-9, 0.0), MotionDirection::DOWN);
  EXPECT_EQ(direction_from_speed(0.0, 0.0), MotionDirection::STOPPED);
}

// --- Debounce

TEST(MotionDirectionDebounce, StartsStopped)
{
  MotionDirectionFilter filter;
  EXPECT_EQ(filter.reported, MotionDirection::STOPPED);
  EXPECT_EQ(motion_direction_update(filter, 3, MotionDirection::STOPPED),
            MotionDirection::STOPPED);
}

TEST(MotionDirectionDebounce, ChangesOnlyAfterConsecutiveReadings)
{
  MotionDirectionFilter filter;
  EXPECT_EQ(motion_direction_update(filter, 3, MotionDirection::UP), MotionDirection::STOPPED);
  EXPECT_EQ(motion_direction_update(filter, 3, MotionDirection::UP), MotionDirection::STOPPED);
  EXPECT_EQ(motion_direction_update(filter, 3, MotionDirection::UP), MotionDirection::UP);
  EXPECT_EQ(motion_direction_update(filter, 3, MotionDirection::UP), MotionDirection::UP);
}

TEST(MotionDirectionDebounce, StopIsDebouncedToo)
{
  MotionDirectionFilter filter;
  for (int k = 0; k < 2; ++k) motion_direction_update(filter, 2, MotionDirection::DOWN);
  ASSERT_EQ(filter.reported, MotionDirection::DOWN);
  EXPECT_EQ(motion_direction_update(filter, 2, MotionDirection::STOPPED), MotionDirection::DOWN);
  EXPECT_EQ(motion_direction_update(filter, 2, MotionDirection::STOPPED),
            MotionDirection::STOPPED);
}

TEST(MotionDirectionDebounce, SpikeIsIgnoredAndCountRestarts)
{
  MotionDirectionFilter filter;
  motion_direction_update(filter, 3, MotionDirection::UP);
  motion_direction_update(filter, 3, MotionDirection::UP);
  // Back to the reported direction before the threshold: the spike is dropped.
  EXPECT_EQ(motion_direction_update(filter, 3, MotionDirection::STOPPED),
            MotionDirection::STOPPED);
  EXPECT_EQ(filter.count, 0);
  // A new run needs the full count again.
  EXPECT_EQ(motion_direction_update(filter, 3, MotionDirection::UP), MotionDirection::STOPPED);
  EXPECT_EQ(motion_direction_update(filter, 3, MotionDirection::UP), MotionDirection::STOPPED);
  EXPECT_EQ(motion_direction_update(filter, 3, MotionDirection::UP), MotionDirection::UP);
}

TEST(MotionDirectionDebounce, AlternatingCandidatesRestartTheCount)
{
  MotionDirectionFilter filter;
  motion_direction_update(filter, 2, MotionDirection::UP);
  // A different new direction restarts the count instead of completing it.
  EXPECT_EQ(motion_direction_update(filter, 2, MotionDirection::DOWN), MotionDirection::STOPPED);
  EXPECT_EQ(motion_direction_update(filter, 2, MotionDirection::DOWN), MotionDirection::DOWN);
}

TEST(MotionDirectionDebounce, ReversalSwitchesDirectly)
{
  MotionDirectionFilter filter;
  for (int k = 0; k < 2; ++k) motion_direction_update(filter, 2, MotionDirection::UP);
  ASSERT_EQ(filter.reported, MotionDirection::UP);
  EXPECT_EQ(motion_direction_update(filter, 2, MotionDirection::DOWN), MotionDirection::UP);
  EXPECT_EQ(motion_direction_update(filter, 2, MotionDirection::DOWN), MotionDirection::DOWN);
}

TEST(MotionDirectionDebounce, OneFrameDisablesDebounce)
{
  MotionDirectionFilter filter;
  EXPECT_EQ(motion_direction_update(filter, 1, MotionDirection::UP), MotionDirection::UP);
  EXPECT_EQ(motion_direction_update(filter, 1, MotionDirection::STOPPED),
            MotionDirection::STOPPED);
  EXPECT_EQ(motion_direction_update(filter, 1, MotionDirection::DOWN), MotionDirection::DOWN);
}
