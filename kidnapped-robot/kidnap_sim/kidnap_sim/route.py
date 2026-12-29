"""Ways through a building whose map is known exactly, and the steering along them."""
import heapq
import math

import numpy as np

COARSE = 2  # cells of the building per cell of the search in each direction
NEAR_WALL = 0.25  # m around the reachable area's edge that a way avoids if it can
LOOKAHEAD = 0.35  # m
TURN_ON_SPOT = math.radians(50)


def costs(building):
    """Return the cost of every coarse cell, infinite where the robot cannot be."""
    rows, columns = (n // COARSE * COARSE for n in building.reachable.shape)
    blocks = building.reachable[:rows, :columns].reshape(
        rows // COARSE, COARSE, columns // COARSE, COARSE)
    free = blocks.all(axis=(1, 3))
    cost = np.where(free, 1.0, np.inf)
    edge = ~free
    for _ in range(round(NEAR_WALL / (COARSE * 0.05))):
        grown = edge.copy()
        for shift, axis in ((1, 0), (-1, 0), (1, 1), (-1, 1)):
            grown |= np.roll(edge, shift, axis)
        edge = grown
        cost[edge] += 1.0  # infinite stays infinite
    return cost


def find_way(cost, start, goal):
    """Return the cheapest way as a list of coarse cells, None if there is none."""
    best, came = {start: 0.0}, {}
    queue = [(0.0, start)]
    while queue:
        _, cell = heapq.heappop(queue)
        if cell == goal:
            way = [cell]
            while cell in came:
                cell = came[cell]
                way.append(cell)
            return way[::-1]
        for dy in (-1, 0, 1):
            for dx in (-1, 0, 1):
                near = cell[0] + dy, cell[1] + dx
                if not (dy or dx) or not np.isfinite(cost[near]):
                    continue
                # A diagonal step must not cut a corner.
                if not (np.isfinite(cost[cell[0], near[1]])
                        and np.isfinite(cost[near[0], cell[1]])):
                    continue
                total = best[cell] + math.hypot(dy, dx) * cost[near]
                if total < best.get(near, math.inf):
                    best[near], came[near] = total, cell
                    heapq.heappush(queue, (total + math.dist(near, goal), near))
    return None


def tour(building):
    """Return the points of a drive from the start through every space and back."""
    cost = costs(building)

    def middle(area):
        """Return the free coarse cell nearest to the middle of a space."""
        row, column = (area.y0 + area.y1) / 2 / COARSE, (area.x0 + area.x1) / 2 / COARSE
        cells = np.argwhere(np.isfinite(cost))
        return tuple(int(v) for v in cells[np.argmin(
            np.hypot(cells[:, 0] - row, cells[:, 1] - column))])

    start = tuple(int(v) // COARSE for v in building.cell_at(*building.start[:2]))
    left = {space.name: middle(space.area) for space in building.spaces}
    way, at = [start], start
    while left:
        name = min(left, key=lambda n: math.dist(left[n], at))
        goal = left.pop(name)
        way += find_way(cost, at, goal)[1:]
        at = goal
    way += find_way(cost, at, start)[1:]
    x, y = building.origin
    size = COARSE * 0.05
    return [(x + (column + 0.5) * size, y + (row + 0.5) * size) for row, column in way]


class Steering:
    """Follows a list of points; asked again and again for the next command."""

    def __init__(self, points, speed):
        self.points = points
        self.speed = speed
        self.at = 0

    @property
    def done(self):
        return self.at >= len(self.points) - 1

    def command(self, x, y, heading):
        """Return speed and turn rate."""
        while not self.done and math.dist(self.points[self.at], (x, y)) < LOOKAHEAD:
            self.at += 1
        goal = self.points[self.at]
        error = math.remainder(math.atan2(goal[1] - y, goal[0] - x) - heading, 2 * math.pi)
        turn = max(-1.5, min(1.5, 2.5 * error))
        if abs(error) > TURN_ON_SPOT:
            return 0.0, turn
        return self.speed * math.cos(error), turn
