#pragma once

namespace racer_core
{

struct DriveCommand
{
  double linear{0.0};   // m/s, forward is positive
  double angular{0.0};  // rad/s, left is positive
};

struct KeyboardDriveConfig
{
  double speed_step{0.2};    // m/s per key press
  double max_speed{2.0};     // m/s
  double turn_rate{1.8};     // rad/s while a steering key is held
  double steer_timeout{0.5};  // s; longer than the usual delay before a held key repeats
};

/// Turns key presses into velocity commands.
///
/// A terminal repeats only the last key held, so "forward and left" cannot be read directly.
/// Speed therefore stays where W and S left it, and steering lasts only while A or D repeats.
class KeyboardDrive
{
public:
  explicit KeyboardDrive(const KeyboardDriveConfig & config = {});

  /// Handles one key at time `now` in seconds. Returns false if the key is not used.
  bool press(char key, double now);

  DriveCommand command(double now) const;

private:
  KeyboardDriveConfig config_;
  double speed_{0.0};
  double steer_{0.0};
  double steer_until_{0.0};
};

}  // namespace racer_core
