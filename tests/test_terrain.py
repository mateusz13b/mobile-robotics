"""The ground is where the maps say."""

import mujoco
import numpy as np
import pytest

from sure_footed.model import build
from sure_footed.terrain import CELL, KINDS, Terrain, flat, training_grounds
from sure_footed.walk import stand, walk


def test_simulator_and_map_agree():
    ground, _ = training_grounds(3, levels=2)
    model = build(ground)
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    rng = np.random.default_rng(0)
    # Next to the points of the grid: between them the simulator uses triangles, and a ray along
    # the very edge of a triangle slips through.
    rows, columns = (rng.integers(1, n - 1, 200) for n in ground.heights.shape)
    x, y = columns * CELL - ground.half[0], rows * CELL - ground.half[1]
    only_ground = np.array([1, 0, 0, 0, 0, 0], dtype=np.uint8)
    ids = np.zeros(1, dtype=np.int32)
    model.geom_group[:] = 1
    model.geom_group[model.geom('ground').id] = 0
    for px, py in zip(x, y):
        drop = mujoco.mj_ray(model, data, np.array([px + 1e-3, py + 1e-3, 9.0]),
                             np.array([0.0, 0, -1]), only_ground, 1, -1, ids)
        assert 9 - drop == pytest.approx(ground.height(px, py), abs=5e-3)


def test_same_seed_same_ground():
    first, _ = training_grounds(5, levels=2)
    second, _ = training_grounds(5, levels=2)
    np.testing.assert_array_equal(first.heights, second.heights)


def test_every_tile_starts_level():
    ground, middles = training_grounds(1)
    assert middles.shape == (6, len(KINDS), 2)
    for x, y in middles.reshape(-1, 2):
        assert ground.height(x + 0.5, y - 0.5) == pytest.approx(ground.height(x, y), abs=1e-6)


def test_feet_get_the_friction_of_the_place():
    ground = flat(6)
    ground.friction[:, : ground.friction.shape[1] // 2] = 0.3
    assert ground.grip(-1, 0) == pytest.approx(0.3)
    assert ground.grip(1, 0) == pytest.approx(0.8)
    model = build(ground)
    walk(stand, 0.1, ground, model)
    front, rear = model.geom('FL_foot').id, model.geom('RL_foot').id
    assert model.geom_friction[front, 0] == pytest.approx(0.8)
    assert model.geom_friction[rear, 0] == pytest.approx(0.3)


def test_robot_stands_on_a_raised_ground():
    ground = Terrain(np.full((101, 101), 1.5), np.full((101, 101), 0.8))
    record = walk(stand, 1, ground)
    assert 0.25 < record.base[-1, 2] - 1.5 < 0.35
