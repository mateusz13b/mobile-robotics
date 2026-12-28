#include "racer_core/keyboard_drive.hpp"

#include <algorithm>
#include <cctype>

namespace racer_core
{

KeyboardDrive::KeyboardDrive(const KeyboardDriveConfig & config)
: config_(config) {}

bool KeyboardDrive::press(char key, double now)
{
  switch (std::tolower(static_cast<unsigned char>(key))) {
    case 'w':
      speed_ = std::min(speed_ + config_.speed_step, config_.max_speed);
      return true;
    case 's':
      speed_ = std::max(speed_ - config_.speed_step, -config_.max_speed);
      return true;
    case 'a':
      steer_ = config_.turn_rate;
      steer_until_ = now + config_.steer_timeout;
      return true;
    case 'd':
      steer_ = -config_.turn_rate;
      steer_until_ = now + config_.steer_timeout;
      return true;
    case ' ':
      speed_ = 0.0;
      steer_ = 0.0;
      return true;
    default:
      return false;
  }
}

DriveCommand KeyboardDrive::command(double now) const
{
  return {speed_, now < steer_until_ ? steer_ : 0.0};
}

}  // namespace racer_core
