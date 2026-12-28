#pragma once

namespace racer_core
{

struct DriveCommand
{
  double linear{0.0};   // m/s, forward is positive
  double angular{0.0};  // rad/s, left is positive
};

}  // namespace racer_core
