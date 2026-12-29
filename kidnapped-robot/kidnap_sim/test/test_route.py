"""Checks that the tour visits every space, keeps clear of walls and can be followed."""
import math

from kidnap_sim.building import generate
from kidnap_sim.route import Steering, tour
import pytest


@pytest.mark.parametrize('seed', range(6))
def test_tour_can_be_driven(seed):
    building = generate(seed)
    points = tour(building)
    assert math.dist(points[0], building.start[:2]) < 0.15
    assert max(math.dist(p, q) for p, q in zip(points, points[1:])) < 0.15

    steering = Steering(points, 0.8)
    x, y, heading = building.start
    visited = set()
    step = 0.05
    for _ in range(round(1200 / step)):
        speed, turn = steering.command(x, y, heading)
        heading += turn * step
        x += speed * step * math.cos(heading)
        y += speed * step * math.sin(heading)
        # The robot itself is inside a circle of 0.28 m, the reachable area keeps 0.30 m.
        assert building.reachable[building.cell_at(x, y)], f'too close to a wall at {x} {y}'
        visited.add(building.space_at(x, y))
        if steering.done:
            break
    assert steering.done
    assert visited >= {space.name for space in building.spaces}
