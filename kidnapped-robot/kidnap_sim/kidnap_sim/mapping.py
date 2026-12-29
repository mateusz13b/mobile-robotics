"""Saves the map of a survey and compares it with the exact one."""
from dataclasses import dataclass

import numpy as np

from .building import CELL

OCCUPIED = 65  # percent, as in the Nav2 map server
SEEN = 0.1  # m


@dataclass(frozen=True)
class Quality:
    median: float  # m from an occupied cell of the map to the nearest wall or furniture
    worst: float  # m, 99th percentile of the same
    walls: float  # share of the visible edges of walls and furniture that are on the map


def write_map(path, grid, resolution, origin):
    """Write a map for the Nav2 map server; grid is in percent, -1 where unknown, y upwards."""
    pixels = np.full(grid.shape, 205, np.uint8)
    pixels[(grid >= 0) & (grid < 20)] = 254
    pixels[grid >= OCCUPIED] = 0
    rows, columns = grid.shape
    path.with_suffix('.pgm').write_bytes(
        b'P5\n%d %d\n255\n' % (columns, rows) + pixels[::-1].tobytes())
    path.with_suffix('.yaml').write_text(
        f'image: {path.stem}.pgm\nmode: trinary\nresolution: {resolution:.4f}\n'
        f'origin: [{origin[0]:.4f}, {origin[1]:.4f}, 0.0]\nnegate: 0\n'
        'occupied_thresh: 0.65\nfree_thresh: 0.196\n')


def nearest(points, others):
    """Return the distance from every point to the nearest of the others."""
    return np.concatenate([
        np.sqrt(((part[:, None] - others[None]) ** 2).sum(axis=2).min(axis=1))
        for part in np.array_split(points, max(1, len(points) // 200))])


def compare(building, grid, resolution, origin):
    """Compare a map with the building; its frame is the pose at the start of the survey."""
    x, y, heading = building.start
    c, s = np.cos(heading), np.sin(heading)
    cells = np.argwhere(grid >= OCCUPIED)[:, ::-1]
    local = np.array(origin) + (cells + 0.5) * resolution
    drawn = np.array([x, y]) + local @ np.array([[c, s], [-s, c]])

    free = ~building.solid
    beside = np.zeros_like(free)
    for shift, axis in ((1, 0), (-1, 0), (1, 1), (-1, 1)):
        beside |= np.roll(free, shift, axis)
    edges = np.argwhere(building.solid & beside)[:, ::-1]
    edges = np.array(building.origin) + (edges + 0.5) * CELL

    to_wall = nearest(drawn, edges)
    return Quality(float(np.median(to_wall)), float(np.percentile(to_wall, 99)),
                   float((nearest(edges, drawn) < SEEN).mean()))
