from dataclasses import dataclass
import math


def wrap_angle(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


@dataclass(frozen=True)
class Pose2D:
    x: float
    y: float
    yaw: float = 0.0


@dataclass(frozen=True)
class Twist2D:
    linear: float = 0.0
    angular: float = 0.0


def simulate_step(pose, command, dt, grid, radius=0.25):
    """Integrate a disk robot, substepping to prevent tunnelling through walls.

    Rotation remains possible when translation is blocked; orientation has no
    effect on a circular collision footprint.
    """
    if not all(math.isfinite(v) for v in (pose.x, pose.y, pose.yaw,
                                          command.linear, command.angular, dt, radius)):
        raise ValueError('Motion inputs must be finite')
    if dt < 0 or radius <= 0:
        raise ValueError('dt must be nonnegative and radius positive')
    if dt == 0:
        return pose
    distance_step = max(grid.resolution*0.45, 1e-4)
    count = max(1, math.ceil(abs(command.linear)*dt/distance_step),
                math.ceil(abs(command.angular)*dt/0.05))
    if count > 10000:
        raise ValueError('Motion interval is too large')
    step = dt/count
    current = pose
    for _ in range(count):
        midpoint = current.yaw+command.angular*step/2
        x = current.x+command.linear*step*math.cos(midpoint)
        y = current.y+command.linear*step*math.sin(midpoint)
        if not grid.is_free(x, y, radius):
            x, y = current.x, current.y
        current = Pose2D(x, y, wrap_angle(current.yaw+command.angular*step))
    return current
