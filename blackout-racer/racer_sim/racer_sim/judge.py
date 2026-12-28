"""Judges a run by the robot's true pose: laps, time and distance to obstacles."""
import math

from racer_sim.track import STEP, WALL_THICKNESS

HALF_LENGTH = 0.20
HALF_WIDTH = 0.19


def _outline():
    for i in range(21):
        x = -HALF_LENGTH + i * 0.02
        yield from ((x, HALF_WIDTH), (x, -HALF_WIDTH))
    for i in range(20):
        y = -HALF_WIDTH + i * 0.02
        yield from ((HALF_LENGTH, y), (-HALF_LENGTH, y))


OUTLINE = list(_outline())  # points along the edge of the robot, 2 cm apart


def box_distance(x, y, half_x, half_y):
    """Return the distance from a point to a box around the origin; negative inside."""
    dx, dy = abs(x) - half_x, abs(y) - half_y
    if dx <= 0 and dy <= 0:
        return max(dx, dy)
    return math.hypot(max(dx, 0), max(dy, 0))


def pillar_distance(x, y, heading, pillar):
    """Return the distance from the robot to a pillar; zero or less is a touch."""
    c, s = math.cos(heading), math.sin(heading)
    dx, dy = pillar.x - x, pillar.y - y
    return box_distance(
        c * dx + s * dy, c * dy - s * dx, HALF_LENGTH, HALF_WIDTH) - pillar.radius


def clearance(x, y, heading, walls, pillars=()):
    """Return the distance from the robot to the nearest obstacle; zero or less is a touch."""
    best = min((pillar_distance(x, y, heading, p) for p in pillars), default=math.inf)
    for wall in walls:
        dx, dy = x - wall.x, y - wall.y
        if math.hypot(dx, dy) > wall.length / 2 + 1.5:
            continue
        c, s = math.cos(wall.yaw), math.sin(wall.yaw)
        # The robot in the frame of the wall.
        wx, wy, turn = c * dx + s * dy, c * dy - s * dx, heading - wall.yaw
        ct, st = math.cos(turn), math.sin(turn)
        half = wall.length / 2, WALL_THICKNESS / 2
        best = min(best, min(
            box_distance(wx + ct * px - st * py, wy + st * px + ct * py, *half)
            for px, py in OUTLINE))
        # A corner of the wall can touch the robot between two outline points.
        for cx in (-half[0], half[0]):
            for cy in (-half[1], half[1]):
                ex, ey = cx - wx, cy - wy
                best = min(best, box_distance(
                    ct * ex + st * ey, ct * ey - st * ex, HALF_LENGTH, HALF_WIDTH))
    return best


class Judge:
    """Follows one run on a generated track."""

    def __init__(self, track):
        self.track = track
        self.lap_times = []
        self.clearance = math.inf  # now
        self.closest = math.inf  # so far
        self.touches = 0
        self.progress = 0  # centreline points passed since the start
        self._touching = False
        self._lap_start = None

    def update(self, x, y, heading, time):
        self.clearance = clearance(x, y, heading, self.track.walls, self.track.pillars)
        line = self.track.centreline
        count = len(line)
        # Search only near the last position, so that no part of the track can be skipped.
        window = round(1.0 / STEP)
        self.progress = min(
            range(self.progress - window, self.progress + window + 1),
            key=lambda i: math.dist(line[i % count], (x, y)))
        if self._lap_start is None:
            if math.dist(line[0], (x, y)) < 0.02:
                return  # still waiting on the start line
            self._lap_start = time
        if self.progress >= count * (len(self.lap_times) + 1):
            self.lap_times.append(time - self._lap_start)
            self._lap_start = time

        self.closest = min(self.closest, self.clearance)
        touching = self.clearance <= 0
        self.touches += touching and not self._touching
        self._touching = touching
