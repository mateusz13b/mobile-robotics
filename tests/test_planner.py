"""The planner finds cheap ways, and the courses keep their promises."""

import numpy as np
import pytest

from sure_footed.courses import BANDS, course
from sure_footed.follow import Follower
from sure_footed.planner import CostMap, by_hand, plan, shortest

torch = pytest.importorskip('torch')


def test_every_band_has_an_easy_piece():
    for seed in range(50):
        one = course(seed)
        assert len(one.pieces) == len(BANDS)
        assert all('easy' in band for band in one.pieces)


def test_shortest_way_is_straight():
    one = course(1)
    found = plan(shortest(one), one.start, one.goal)
    straight = np.linalg.norm(one.goal - one.start)
    assert found.cost == pytest.approx(straight, rel=0.01)


def test_goes_round_a_wall_with_a_gap():
    costs = shortest(None)
    # A wall at x = 0 with one opening at y = 3
    columns = slice(33, 38)
    costs.cost[:, :, columns] = 100
    costs.cost[:, 37:43, columns] = 1
    found = plan(costs, (-5, -2), (5, -2))
    crossing = np.interp(0, found.points[:, 0], found.points[:, 1])
    assert 2.4 < crossing < 3.4
    assert found.cost < 1.1 * 2 * np.hypot(5, 5)


def test_direction_matters():
    shape = shortest(None).cost.shape
    cost = np.ones(shape)
    cost[0] = 5  # heading 0: along +x
    costs = CostMap(cost, np.ones(shape))
    there = costs.between(np.array([-1.0, 0]), np.array([1.0, 0]))
    back = costs.between(np.array([1.0, 0]), np.array([-1.0, 0]))
    assert (there, back) == (pytest.approx(10), pytest.approx(2))


def test_hand_rules_avoid_blocks():
    for seed in (0, 3, 4):
        one = course(seed)
        found = plan(by_hand(one), one.start, one.goal)
        heights = one.ground.height(*found.points.T)
        assert heights.max() < 0.34


def test_follower_reaches_the_end():
    follower = Follower([(0, 0), (2, 0), (2, 2)], [0.5, 0.8])
    place, heading = np.zeros(2), 0.0
    for _ in range(600):
        forward, _, turn = follower.command(place, heading)
        heading += turn * 0.02
        place = place + 0.02 * forward * np.array([np.cos(heading), np.sin(heading)])
    np.testing.assert_allclose(place, (2, 2), atol=0.3)
