#include <gtest/gtest.h>

#include <string>

#include "fira_parking/apply_key.hpp"

using fira_parking::Command;

static Command press(const std::string & keys)
{
  Command cmd;
  for (char key : keys) {
    cmd = fira_parking::applyKey(key, cmd);
  }
  return cmd;
}

TEST(ApplyKey, FixedSpeedSteeringStepsAndStop)
{
  EXPECT_EQ(press("w").speed, fira_parking::kDriveSpeed);
  EXPECT_EQ(press("wwwww").speed, fira_parking::kDriveSpeed);
  EXPECT_EQ(press("ws").speed, -fira_parking::kDriveSpeed);
  EXPECT_GT(press("a").steer, 0.0);
  EXPECT_LT(press("d").steer, 0.0);
  EXPECT_EQ(press("aaaddd").steer, 0.0);
  EXPECT_EQ(press(std::string(50, 'a')).steer, fira_parking::kMaxSteer);
  EXPECT_EQ(press(std::string(50, 'd')).steer, -fira_parking::kMaxSteer);
  EXPECT_EQ(press("wac").steer, 0.0);
  EXPECT_EQ(press("wac").speed, fira_parking::kDriveSpeed);
  EXPECT_EQ(press("wa ").speed, 0.0);
  EXPECT_EQ(press("wa ").steer, 0.0);
}
