"""Find a way over a course: RRT* on a map of costs, then smoothing.

All three planners share this code. They differ only in the map, which says what a metre costs at
a place in a direction.
"""

from dataclasses import dataclass

import numpy as np
from scipy.optimize import minimize

from .cost import STRETCH, features, hand_features, look
from .courses import LENGTH, WIDTH

GRID = 0.2  # m
HEADINGS = 16
SPEEDS = (0.4, 0.6, 0.8, 1.0)
RIM = 0.5  # m to keep from the end of the world
SAMPLES = 1500
REACH = 1.2  # m, the longest step of the tree


class CostMap:
    """The cost of a metre at (x, y) in a direction, and the speed to walk with there."""

    def __init__(self, cost, speed):
        self.cost, self.speed = cost, speed  # both [heading, row, column]

    def _index(self, points, heading):
        column = (points[..., 0] + LENGTH / 2) / GRID
        row = (points[..., 1] + WIDTH / 2) / GRID
        turn = np.rint(heading / (2 * np.pi / HEADINGS)).astype(int) % HEADINGS
        return turn, row, column

    def at(self, points, heading):
        """Linear between the places of the grid."""
        turn, row, column = self._index(points, heading)
        _, rows, columns = self.cost.shape
        row, column = row.clip(0, rows - 1.001), column.clip(0, columns - 1.001)
        r, c = row.astype(int), column.astype(int)
        v, u = row - r, column - c
        z = self.cost
        return ((z[turn, r, c] * (1 - u) + z[turn, r, c + 1] * u) * (1 - v)
                + (z[turn, r + 1, c] * (1 - u) + z[turn, r + 1, c + 1] * u) * v)

    def speed_at(self, points, heading):
        turn, row, column = self._index(points, heading)
        _, rows, columns = self.cost.shape
        return self.speed[turn, np.rint(row).astype(int).clip(0, rows - 1),
                          np.rint(column).astype(int).clip(0, columns - 1)]

    def between(self, starts, ends):
        """The cost of straight pieces, going from starts to ends (the way back differs)."""
        starts, ends = np.broadcast_arrays(starts, ends)
        way = ends - starts
        length = np.linalg.norm(way, axis=-1)
        heading = np.arctan2(way[..., 1], way[..., 0])
        parts = max(int(np.ceil(length.max(initial=0) / 0.1)), 1)
        share = (np.arange(parts) + 0.5) / parts
        points = starts[..., None, :] + share[:, None] * way[..., None, :]
        return self.at(points, heading[..., None]).mean(axis=-1) * length


def _poses():
    x = np.arange(round(LENGTH / GRID) + 1) * GRID - LENGTH / 2
    y = np.arange(round(WIDTH / GRID) + 1) * GRID - WIDTH / 2
    heading = np.arange(HEADINGS) * 2 * np.pi / HEADINGS
    heading, y, x = np.meshgrid(heading, y, x, indexing='ij')
    # The map is about the middle of a stretch, the network about its start.
    return (x - np.cos(heading) * STRETCH / 2, y - np.sin(heading) * STRETCH / 2, heading)


def shortest(course, speed=0.8):
    """Only the length counts."""
    shape = _poses()[0].shape
    return CostMap(np.ones(shape), np.full(shape, speed))


def by_hand(course, speed=0.8, step_weight=20.0, slope_weight=3.0, slip_weight=10.0):
    """Length, and a price for high steps, steep slopes and slippery ground."""
    x, y, heading = _poses()
    heights, friction = look(course.ground, x, y, heading)
    step, slope = hand_features(heights)
    slip = (0.5 - friction.min(axis=-1)).clip(min=0)
    return CostMap(1 + step_weight * step + slope_weight * slope + slip_weight * slip,
                   np.full(x.shape, speed))


def learned(course, network, energy_weight=0.02, risk_weight=30.0, speeds=SPEEDS):
    """Seconds + energy_weight * joules + risk_weight * -log(chance to pass), per metre."""
    x, y, heading = _poses()
    heights, friction = look(course.ground, x, y, heading)
    totals = []
    for speed in speeds:
        seen = features(heights, friction, np.full(x.shape, speed, dtype=np.float32))
        seconds, joules, risk = network.predict(seen.reshape(-1, seen.shape[-1]))
        totals.append((seconds + energy_weight * joules
                       - risk_weight * np.log1p(-risk.clip(0, 0.999))).reshape(x.shape) / STRETCH)
    totals = np.array(totals)
    best = totals.argmin(axis=0)
    return CostMap(np.take_along_axis(totals, best[None], axis=0)[0], np.array(speeds)[best])


@dataclass
class Plan:
    points: np.ndarray
    speeds: np.ndarray  # one per piece
    cost: float
    tree: tuple  # points and parents, for the pictures


def rrt_star(costs, start, goal, seed=0, samples=SAMPLES):
    """Grow a tree of ways from the start; every new point may offer its neighbours a cheaper one.
    """
    rng = np.random.default_rng(seed)
    half = np.array([LENGTH / 2, WIDTH / 2]) - RIM
    points = np.empty((samples + 1, 2))
    parent = np.full(samples + 1, -1)
    price = np.full(samples + 1, np.inf)  # from the start to the point
    points[0], price[0] = start, 0
    children = [[] for _ in range(samples + 1)]
    count = 1
    while count <= samples:
        sample = goal if count == samples else rng.uniform(-half, half)
        gaps = np.linalg.norm(points[:count] - sample, axis=1)
        nearest = int(gaps.argmin())
        if gaps[nearest] > REACH and count < samples:
            sample = points[nearest] + (sample - points[nearest]) * REACH / gaps[nearest]
            gaps = np.linalg.norm(points[:count] - sample, axis=1)
        # The radius shrinks as the tree grows denser, as the proof of RRT* asks.
        radius = max(min(REACH, 9 * np.sqrt(np.log(count + 1) / (count + 1))), 0.5)
        near = np.flatnonzero(gaps <= radius)
        if not len(near):
            near = np.array([nearest])
        there = price[near] + costs.between(points[near], sample)
        best = int(there.argmin())
        points[count], parent[count], price[count] = sample, near[best], there[best]
        children[near[best]].append(count)
        through = price[count] + costs.between(sample, points[near])
        for i in np.flatnonzero(through < price[near] - 1e-9):
            point = near[i]
            children[parent[point]].remove(point)
            parent[point] = count
            children[count].append(point)
            gain, below = price[point] - through[i], [point]
            while below:  # everything behind the point gets cheaper as well
                one = below.pop()
                price[one] -= gain
                below.extend(children[one])
        count += 1
    way = [samples]
    while parent[way[-1]] >= 0:
        way.append(parent[way[-1]])
    return points[way[::-1]], float(price[samples]), (points, parent)


def resample(points, step):
    along = np.r_[0, np.cumsum(np.linalg.norm(np.diff(points, axis=0), axis=1))]
    places = np.linspace(0, along[-1], max(round(along[-1] / step), 1) + 1)
    return np.stack([np.interp(places, along, axis) for axis in points.T], axis=1)


def smooth(costs, points, bend_weight=0.5):
    """Move the points of the way to make it cheaper and less crooked."""
    points = resample(points, 0.5)
    if len(points) < 3:
        return points
    half = np.array([LENGTH / 2, WIDTH / 2]) - RIM

    def price(inner):
        """One price per row of `inner`, so that the slope comes from one call."""
        ways = np.empty((len(inner), *points.shape))
        ways[:, 0], ways[:, -1] = points[0], points[-1]
        ways[:, 1:-1] = inner.reshape(len(inner), -1, 2)
        ground = costs.between(ways[:, :-1], ways[:, 1:]).sum(axis=1)
        bends = np.diff(ways, n=2, axis=1) / 0.5
        return ground + bend_weight * (bends ** 2).sum(axis=(1, 2))

    def price_and_slope(inner, step=0.02):
        moves = step * np.eye(len(inner))
        all_prices = price(np.concatenate((inner[None], inner + moves, inner - moves)))
        n = len(inner)
        return all_prices[0], (all_prices[1:n + 1] - all_prices[n + 1:]) / (2 * step)

    first = points[1:-1].ravel()
    borders = [(-h, h) for _ in range(len(points) - 2) for h in half]
    found = minimize(price_and_slope, first, jac=True, method='L-BFGS-B', bounds=borders,
                     options={'maxiter': 60})
    if found.fun < price(first[None])[0]:
        points[1:-1] = found.x.reshape(-1, 2)
    return points


def plan(costs, start, goal, seed=0):
    """The way from start to goal with a speed for every piece."""
    points, _, tree = rrt_star(costs, np.asarray(start, float), np.asarray(goal, float), seed)
    points = smooth(costs, points)
    way = np.diff(points, axis=0)
    speeds = costs.speed_at((points[1:] + points[:-1]) / 2, np.arctan2(way[:, 1], way[:, 0]))
    return Plan(points, speeds, float(costs.between(points[:-1], points[1:]).sum()), tree)
