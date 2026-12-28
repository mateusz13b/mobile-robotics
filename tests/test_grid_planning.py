"""Independent contracts for coordinate conversion and collision-aware A*."""

import math

import numpy as np
import pytest

from cleaner_app.planning.astar import PlanningError, plan_path
from cleaner_app.world.grid import GridMap


def open_grid(rows=100, cols=100, resolution=0.1, wall=None):
    occupied = np.zeros((rows, cols), dtype=bool)
    occupied[[0, -1], :] = True
    occupied[:, [0, -1]] = True
    if wall is not None:
        occupied[wall] = True
    return GridMap(occupied, resolution)


def test_cell_coordinates_are_centers_and_bottom_up():
    grid = GridMap(np.zeros((6, 8), dtype=bool), 0.1, origin_x=-1.0, origin_y=2.0)
    assert grid.world_to_cell(-0.99, 2.01) == (0, 0)
    assert grid.world_to_cell(-0.21, 2.59) == (5, 7)
    assert grid.cell_to_world(0, 0) == pytest.approx((-0.95, 2.05))
    assert grid.cell_to_world(5, 7) == pytest.approx((-0.25, 2.55))
    for row in range(6):
        for col in range(8):
            assert grid.world_to_cell(*grid.cell_to_world(row, col)) == (row, col)


@pytest.mark.parametrize("point", [(-0.001, 0.5), (1.0, 0.5), (0.5, -0.001), (0.5, 1.0)])
def test_out_of_bounds_coordinates_do_not_wrap(point):
    grid = GridMap(np.zeros((10, 10), dtype=bool), 0.1)
    with pytest.raises(ValueError):
        grid.world_to_cell(*point)
    assert not grid.is_free(*point, radius=0.0)


@pytest.mark.parametrize("cell", [(-1, 0), (0, -1), (10, 0), (0, 10)])
def test_invalid_cells_are_rejected(cell):
    grid = GridMap(np.zeros((10, 10), dtype=bool), 0.1)
    with pytest.raises(ValueError):
        grid.cell_to_world(*cell)


def test_footprint_checks_walls_and_world_boundary():
    occupied = np.zeros((100, 100), dtype=bool)
    occupied[50, 50] = True
    grid = GridMap(occupied, 0.1)
    assert not grid.is_free(5.05, 5.05, radius=0.0)
    assert not grid.is_free(5.25, 5.05, radius=0.30)
    assert grid.is_free(5.55, 5.05, radius=0.30)
    assert not grid.is_free(0.15, 5.0, radius=0.30)
    assert not grid.is_free(9.85, 5.0, radius=0.30)


def test_astar_detours_around_obstacle_without_crossing_it():
    grid = open_grid(wall=(slice(1,75),slice(48,53)))
    start, goal = (2.05, 3.05), (7.05, 3.05)
    result = plan_path(grid, start, goal, radius=0.30)
    assert len(result.path) >= 2
    assert result.path[0] == pytest.approx(start, abs=0.08)
    assert result.path[-1] == pytest.approx(goal, abs=0.08)
    assert result.distance > math.dist(start, goal) + 1.0
    for a, b in zip(result.path, result.path[1:]):
        steps = max(1, math.ceil(math.dist(a, b) / 0.025))
        for step in range(steps + 1):
            ratio = step / steps
            x = a[0] + ratio * (b[0] - a[0])
            y = a[1] + ratio * (b[1] - a[1])
            assert grid.is_free(x, y, radius=0.30), (a, b, x, y)


def test_astar_cannot_squeeze_diagonally_between_touching_obstacles():
    occupied = np.ones((5, 5), dtype=bool)
    occupied[1, 1] = False
    occupied[2, 2] = False
    grid = GridMap(occupied, 1.0)
    with pytest.raises(PlanningError):
        plan_path(grid, (1.5, 1.5), (2.5, 2.5), radius=0.0)


@pytest.mark.parametrize("goal", [(20.0, 5.0), (-1.0, 5.0), (5.05, 5.05), (0.15, 5.0)])
def test_invalid_or_footprint_blocked_goals_are_rejected(goal):
    occupied = np.zeros((100, 100), dtype=bool)
    occupied[50, 50] = True
    grid = GridMap(occupied, 0.1)
    with pytest.raises(PlanningError):
        plan_path(grid, (2.05, 2.05), goal, radius=0.30)


def test_unreachable_goal_is_reported_without_hanging():
    grid = open_grid(wall=(slice(None),50))
    with pytest.raises(PlanningError):
        plan_path(grid, (2.05, 5.05), (7.05, 5.05), radius=0.30, timeout=0.5)


def test_start_equals_goal_is_safe_and_has_no_distance():
    grid = open_grid()
    result = plan_path(grid, (2.05, 2.05), (2.05, 2.05), radius=0.30)
    assert result.path
    assert result.distance == pytest.approx(0.0)


def test_expansion_budget_is_enforced():
    grid = open_grid()
    with pytest.raises(PlanningError):
        plan_path(grid, (1.05, 1.05), (8.05, 8.05), radius=0.30, max_expansions=1)
