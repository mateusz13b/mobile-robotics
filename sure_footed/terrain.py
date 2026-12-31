"""The ground: a map of heights and a map of friction, made from a seed."""

import mujoco
import numpy as np

CELL = 0.05  # m
TILE = 8.0  # m, one training ground
KINDS = ('rough', 'slope', 'stairs up', 'stairs down', 'rubble')


class Terrain:
    """Heights and friction on a grid; row follows y, column follows x, the middle is (0, 0)."""

    def __init__(self, heights, friction, cell=CELL):
        self.heights = np.asarray(heights, dtype=np.float32)
        self.friction = np.asarray(friction, dtype=np.float32)
        self.cell = cell
        rows, columns = self.heights.shape
        self.half = np.array([(columns - 1) * cell / 2, (rows - 1) * cell / 2])

    def height(self, x, y):
        """The height of the ground, linear between the points of the grid."""
        rows, columns = self.heights.shape
        column = np.clip((np.asarray(x) + self.half[0]) / self.cell, 0, columns - 1.001)
        row = np.clip((np.asarray(y) + self.half[1]) / self.cell, 0, rows - 1.001)
        c, r = column.astype(int), row.astype(int)
        u, v = column - c, row - r
        z = self.heights
        return ((z[r, c] * (1 - u) + z[r, c + 1] * u) * (1 - v)
                + (z[r + 1, c] * (1 - u) + z[r + 1, c + 1] * u) * v)

    def grip(self, x, y):
        """The friction of the nearest point of the grid."""
        rows, columns = self.friction.shape
        c = np.clip(np.rint((np.asarray(x) + self.half[0]) / self.cell), 0, columns - 1)
        r = np.clip(np.rint((np.asarray(y) + self.half[1]) / self.cell), 0, rows - 1)
        return self.friction[r.astype(int), c.astype(int)]

    def add_to(self, spec):
        """Add the ground to a MuJoCo model."""
        lowest = float(self.heights.min())
        spread = max(float(self.heights.max()) - lowest, 0.01)
        rows, columns = self.heights.shape
        spec.add_hfield(name='ground', nrow=rows, ncol=columns,
                        size=[*self.half, spread, 0.5],
                        userdata=((self.heights - lowest) / spread).ravel())
        spec.worldbody.add_geom(name='ground', type=mujoco.mjtGeom.mjGEOM_HFIELD,
                                hfieldname='ground', pos=[0, 0, lowest], contype=0,
                                conaffinity=1, rgba=[0.55, 0.58, 0.55, 1])


def flat(side=20.0, friction=0.8):
    """A level ground."""
    points = round(side / CELL) + 1
    return Terrain(np.zeros((points, points)), np.full((points, points), friction))


def patch(kind, difficulty, rng, points):
    """Heights of one square ground with a level place in the middle to start from.

    `difficulty` goes from 0 to 1.
    """
    line = (np.arange(points) - (points - 1) / 2) * CELL
    x, y = np.meshgrid(line, line)
    # How far a point is outside the level place, along the longer axis: rings around the middle.
    outside = np.maximum(np.maximum(abs(x), abs(y)) - 0.8, 0)
    if kind == 'rough':
        coarse = rng.uniform(-1, 1, (points // 4 + 2, points // 4 + 2))
        heights = np.kron(coarse, np.ones((4, 4)))[:points, :points] * (0.01 + 0.05 * difficulty)
    elif kind == 'slope':
        heights = outside * (0.05 + 0.4 * difficulty) * rng.choice([-1, 1])
    elif kind in ('stairs up', 'stairs down'):
        rise, tread = 0.03 + 0.13 * difficulty, rng.uniform(0.3, 0.45)
        heights = np.ceil(outside / tread) * rise * (1 if kind == 'stairs up' else -1)
    elif kind == 'rubble':
        heights = np.zeros((points, points))
        for _ in range(round(2.0 * (points * CELL) ** 2)):
            row, column = rng.integers(0, points, 2)
            depth, width = rng.integers(5, 17, 2)
            heights[row:row + depth, column:column + width] = (
                rng.uniform(0.2, 1) * (0.03 + 0.15 * difficulty))
    else:
        raise ValueError(f'unknown ground: {kind}')
    if kind in ('rough', 'rubble'):
        heights = np.where(outside > 0, heights, 0)
    return heights


def training_grounds(seed, levels=6):
    """One big ground: a column of tiles per kind, each row harder than the one before.

    Returns the ground and the middles of the tiles, indexed by level and kind.
    """
    rng = np.random.default_rng(seed)
    points, rim = round(TILE / CELL), round(4 / CELL)
    shape = (levels * points + 2 * rim + 1, len(KINDS) * points + 2 * rim + 1)
    heights, friction = np.zeros(shape), np.full(shape, 0.8)
    middles = np.zeros((levels, len(KINDS), 2))
    for level in range(levels):
        for k, kind in enumerate(KINDS):
            row, column = rim + level * points, rim + k * points
            here = np.s_[row:row + points, column:column + points]
            difficulty = level / max(levels - 1, 1)
            heights[here] = patch(kind, difficulty, rng, points)
            friction[here] = rng.uniform(0.5, 1.0)
            for _ in range(level):
                r, c = rng.integers(0, points - 30, 2)
                friction[row + r:row + r + 30, column + c:column + c + 30] = rng.uniform(0.25, 0.4)
            middles[level, k] = column + (points - 1) / 2, row + (points - 1) / 2
    ground = Terrain(heights, friction)
    return ground, middles * CELL - ground.half
