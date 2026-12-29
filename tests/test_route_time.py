"""Routes through the furnished house are driven at a useful speed, not in centimetre steps."""

import math
from pathlib import Path

import pytest

from cleaner_app.control.follower import PathFollower
from cleaner_app.planning.astar import plan_path
from cleaner_app.robot.kinematics import Pose2D, simulate_step
from cleaner_app.world.generation import generate_world
from cleaner_app.world.grid import GridMap

HOUSE = Path(__file__).resolve().parents[1]/'src'/'cleaner_bringup'/'maps'/'house.png'
STATION = 2.5, 4.5
SPEED = .6  # m/s


def drive(grid, path, limit):
    """Return the simulated time for a path, which must stay clear of everything."""
    follower = PathFollower(max_linear=SPEED, max_angular=1.5, tolerance=.08)
    follower.set_path(path)
    pose, time = Pose2D(*path[0]), 0.
    while time < limit:
        command = follower.command(pose)
        if follower.done:
            return time
        # Less than the planned 0.30 m, so the safety margin may be used but never all of it.
        pose = simulate_step(pose, command, .05, grid, radius=.27)
        assert grid.is_free(pose.x, pose.y, radius=.27)
        time += .05
    return math.inf


@pytest.mark.parametrize('seed', [1, 3, 42])
def test_routes_to_all_rubbish_take_a_reasonable_time(seed):
    world = generate_world(GridMap.from_png(HOUSE), seed=seed)
    for item in world.waste:
        route = plan_path(world.grid, STATION, (item.x, item.y), radius=.30, timeout=30.)
        limit = 5+2.5*route.distance/SPEED
        assert drive(world.grid, route.path, limit) < limit, (
            f'{route.distance:.1f} m to item {item.id} with {len(route.path)} points')
