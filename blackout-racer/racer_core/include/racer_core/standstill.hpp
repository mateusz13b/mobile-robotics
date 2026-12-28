#pragma once

#include "racer_core/drive_command.hpp"

namespace racer_core
{

/// Gets the robot going again when it stands although its driver wants to move.
///
/// The driver sees the robot as a circle, the safety gate as a rectangle. Right beside an obstacle
/// the driver may insist on a turn that the gate can never allow, and both would wait forever.
/// After `patience` seconds the robot goes straight for `retreat` seconds instead: back, or if
/// that does not work either, forward.
class Standstill
{
public:
  explicit Standstill(double patience = 0.5, double retreat = 0.7, double speed = 0.3);

  /// Passes the driver's command on, or replaces it. `now` is in seconds.
  DriveCommand resolve(const DriveCommand & wanted, const DriveCommand & motion, double now);

private:
  double patience_;
  double retreat_;
  double speed_;
  double moved_{-1.0};  // when the robot last moved or was told to stand
  double until_{-1.0};  // end of the present retreat
  double way_{1.0};     // of the last retreat: 1 forward, -1 back
};

}  // namespace racer_core
