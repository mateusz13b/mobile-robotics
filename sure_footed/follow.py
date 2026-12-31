"""Follow a path: from the place of the robot to the speed it should walk with."""

import numpy as np

AHEAD = 0.5  # m, the point of the path the robot heads for


def heading_of(data):
    w, x, y, z = data.qpos[3:7]
    return np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


class Follower:
    """Pure pursuit along straight pieces, each with a speed of its own."""

    def __init__(self, points, speeds):
        self.points = np.asarray(points, dtype=float)
        self.speeds = np.broadcast_to(speeds, len(self.points) - 1)
        steps = np.linalg.norm(np.diff(self.points, axis=0), axis=1)
        self.along = np.r_[0, np.cumsum(steps)]
        self.done = 0.0  # m along the path

    def _at(self, distance):
        return np.array([np.interp(distance, self.along, axis) for axis in self.points.T])

    def command(self, place, heading):
        """The wanted forward, sideways and turning speed."""
        # The nearest place of the path, but never back and never far ahead.
        near = np.linspace(self.done, min(self.done + 1.0, self.along[-1]), 21)
        gaps = np.linalg.norm([self._at(d) - place for d in near], axis=1)
        self.done = near[int(gaps.argmin())]
        aim = self._at(min(self.done + AHEAD, self.along[-1])) - place
        turn = np.arctan2(aim[1], aim[0]) - heading
        turn = np.arctan2(np.sin(turn), np.cos(turn))
        piece = min(np.searchsorted(self.along, self.done, 'right') - 1, len(self.speeds) - 1)
        # Turn first, then walk: a robot that looks away does not go forward.
        forward = self.speeds[piece] * max(np.cos(turn), 0) ** 2
        return forward, 0.0, float(np.clip(2 * turn, -1, 1))
