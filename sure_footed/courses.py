"""Courses for the planners: three bands lie across the way, each made of four different pieces.

Every band has at least one easy piece, so there is always a way round. The straight line meets at
least one piece that is not easy.
"""

from dataclasses import dataclass

import numpy as np

from .terrain import CELL, Terrain

LENGTH, WIDTH = 14.0, 10.0  # m
BANDS = (-3.25, 0.0, 3.25)  # m, the middles of the bands
DEPTH, PIECES = 2.0, 4
OBSTACLES = ('stairs', 'ridge', 'rubble', 'slippery', 'block')


@dataclass
class Course:
    ground: Terrain
    start: np.ndarray
    goal: np.ndarray
    pieces: list  # names, band by band


def _piece(kind, hardness, rng, shape):
    """Heights and friction of one piece; rows go across, columns along the way."""
    rows, columns = shape
    # 0 at the edges of the band, 1 in the middle
    along = 1 - abs(np.linspace(-1, 1, columns))
    heights, friction = np.zeros(shape), np.full(shape, rng.uniform(0.6, 1.0))
    if kind == 'stairs':
        rise, treads = 0.05 + 0.15 * hardness, 3
        heights += np.minimum(np.ceil(along * (treads + 1) - 1e-9), treads).clip(0) * rise
    elif kind == 'ridge':
        heights += along * DEPTH / 2 * (0.15 + 0.55 * hardness)
    elif kind == 'rubble':
        for _ in range(round(3 * rows * columns * CELL ** 2)):
            row, column = rng.integers(0, rows), rng.integers(0, columns)
            depth, width = rng.integers(4, 13, 2)
            heights[row:row + depth, column:column + width] = (
                rng.uniform(0.2, 1) * (0.05 + 0.2 * hardness))
    elif kind == 'slippery':
        heights += along * DEPTH / 2 * 0.3 * hardness
        friction[:] = 0.4 - 0.25 * hardness
    elif kind == 'block':
        heights[:, 2:-2] = 0.35 + 0.25 * hardness
    elif kind == 'easy':
        heights += rng.uniform(0, 0.02, shape)
    return heights, friction


def course(seed):
    """The course of a seed."""
    rng = np.random.default_rng([seed, 77])
    shape = round(WIDTH / CELL) + 1, round(LENGTH / CELL) + 1
    heights, friction = rng.uniform(0, 0.01, shape), np.full(shape, 0.8)
    start = np.array([-LENGTH / 2 + 1, rng.uniform(-3, 3)])
    goal = np.array([LENGTH / 2 - 1, rng.uniform(-3, 3)])
    borders = np.linspace(0, shape[0], PIECES + 1).round().astype(int)
    names = []
    must_be_hard = rng.integers(len(BANDS))
    for b, middle in enumerate(BANDS):
        kinds = list(rng.choice(OBSTACLES, PIECES))
        # Where the straight line meets this band
        y = np.interp(middle, (start[0], goal[0]), (start[1], goal[1]))
        met = int(np.clip((y + WIDTH / 2) / (WIDTH / PIECES), 0, PIECES - 1))
        others = [i for i in range(PIECES) if b != must_be_hard or i != met]
        kinds[rng.choice(others)] = 'easy'
        first = round((middle - DEPTH / 2 + LENGTH / 2) / CELL)
        columns = slice(first, first + round(DEPTH / CELL) + 1)
        for i, kind in enumerate(kinds):
            rows = slice(borders[i], borders[i + 1])
            size = borders[i + 1] - borders[i], columns.stop - columns.start
            heights[rows, columns], friction[rows, columns] = _piece(
                kind, rng.uniform(0.1, 1), rng, size)
        names.append(kinds)
    return Course(Terrain(heights, friction), start, goal, names)
