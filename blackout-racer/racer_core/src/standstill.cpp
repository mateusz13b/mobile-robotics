#include "racer_core/standstill.hpp"

#include <cmath>

namespace racer_core
{
namespace
{

constexpr double kMoving = 0.05;    // m/s
constexpr double kTurning = 0.1;    // rad/s
constexpr double kFreeSpeed = 0.5;  // m/s, the robot is on its way again

}  // namespace

Standstill::Standstill(double patience, double retreat, double speed)
: patience_(patience), retreat_(retreat), speed_(speed) {}

DriveCommand Standstill::resolve(
  const DriveCommand & wanted, const DriveCommand & motion, double now)
{
  if (std::abs(motion.linear) > kFreeSpeed) {way_ = 1.0;}  // start with back next time
  if (now < until_) {return {way_ * speed_, 0.0};}

  const bool moves =
    std::abs(motion.linear) > kMoving || std::abs(motion.angular) > kTurning;
  const bool wants = wanted.linear != 0.0 || wanted.angular != 0.0;
  if (moves || !wants || moved_ < 0.0) {moved_ = now;}
  if (now - moved_ < patience_) {return wanted;}

  way_ = -way_;
  until_ = now + retreat_;
  moved_ = until_;
  return {way_ * speed_, 0.0};
}

}  // namespace racer_core
