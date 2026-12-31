#pragma once

#include <algorithm>
#include <cmath>

namespace fira_parking
{

constexpr double kDriveSpeed = 0.5;  // m/s, forward and reverse
constexpr double kSteerStep = 0.11;  // rad
constexpr double kMaxSteer = 0.55;   // rad, car limit; positive is left

struct Command
{
  double speed = 0.0;
  double steer = 0.0;
};

// Returns the new command after one key press. Holding a throttle key changes nothing.
inline Command applyKey(char key, Command cmd)
{
  switch (key) {
    case 'w': cmd.speed = kDriveSpeed; break;
    case 's': cmd.speed = -kDriveSpeed; break;
    case 'a': cmd.steer += kSteerStep; break;
    case 'd': cmd.steer -= kSteerStep; break;
    case 'c': cmd.steer = 0.0; break;
    case ' ': return {};
    default: return cmd;
  }
  // Rounding keeps repeated steps landing on exactly zero.
  cmd.steer = std::clamp(std::round(cmd.steer * 100.0) / 100.0, -kMaxSteer, kMaxSteer);
  return cmd;
}

}  // namespace fira_parking
