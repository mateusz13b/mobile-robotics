"""Finite, seeded worlds with a connected robot-centre free space."""
from __future__ import annotations

from dataclasses import dataclass
import math

import cv2
import numpy as np

from cleaner_app.world.grid import GridMap, planning_clearance


@dataclass(frozen=True)
class Obstacle:
    kind: str
    x: float
    y: float
    size: float  # square side for cabinets, radius for tables


@dataclass(frozen=True)
class WasteItem:
    id: int
    kind: str
    x: float
    y: float
    radius: float


@dataclass(frozen=True)
class World:
    grid: GridMap
    obstacles: list[Obstacle]
    waste: list[WasteItem]
    attempts: int


def obstacle_mask(grid, obstacle):
    """Rasterize conservatively in the map's bottom-up array convention."""
    mask = np.zeros(grid.shape, np.uint8)
    row, col = grid.world_to_cell(obstacle.x, obstacle.y)
    if obstacle.kind == 'cabinet':
        half = math.ceil(obstacle.size/(2*grid.resolution))
        cv2.rectangle(mask,(col-half,row-half),(col+half,row+half),1,-1)
    elif obstacle.kind == 'table':
        cv2.circle(mask,(col,row),math.ceil(obstacle.size/grid.resolution),1,-1)
    else:
        raise ValueError(f'Unknown obstacle kind: {obstacle.kind}')
    return mask.astype(bool)


def _connected(free, anchors, grid):
    count, labels = cv2.connectedComponents(free.astype(np.uint8),connectivity=4)
    if count != 2:
        return False
    return all(labels[grid.world_to_cell(*point)] != 0 for point in anchors)


def generate_world(base, seed=42, num_cabinets=4, num_tables=4, waste_count=10,
                   robot_radius=.25, safety_margin=.05, min_gap=.15,
                   anchors=((2.5,4.5),), protected_radius=.60, max_attempts=300):
    if any(n < 0 or int(n) != n for n in (num_cabinets,num_tables,waste_count)):
        raise ValueError('Object counts must be nonnegative integers')
    if max_attempts < 1 or robot_radius <= 0 or min(safety_margin,min_gap,protected_radius) < 0:
        raise ValueError('Invalid placement limits or footprint')
    if not anchors:
        raise ValueError('At least one protected/reachable anchor is required')
    clearance = planning_clearance(robot_radius+safety_margin,base.resolution)
    if not _connected(base.free_mask(clearance),anchors,base):
        raise ValueError('Base map is not connected for the configured robot footprint')
    rng = np.random.default_rng(None if seed < 0 else seed)
    occupied = base.occupied.copy()
    grid = base
    obstacles, attempts = [], 0
    protected = np.zeros(base.shape,np.uint8)
    for point in anchors:
        row,col = base.world_to_cell(*point)
        cv2.circle(protected,(col,row),math.ceil(protected_radius/base.resolution),1,-1)
    gap = math.ceil(min_gap/base.resolution)
    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE,(2*gap+1,2*gap+1))
    width,height = base.shape[1]*base.resolution,base.shape[0]*base.resolution
    for kind,count in [('table',num_tables),('cabinet',num_cabinets)]:
        for _ in range(count):
            for _ in range(max_attempts):
                attempts += 1
                size = float(rng.uniform(.4,.6) if kind=='table' else rng.uniform(.5,.8))
                extent = size if kind=='table' else size/2
                margin = extent+min_gap+base.resolution
                if width <= 2*margin or height <= 2*margin:
                    break
                item = Obstacle(kind, float(rng.uniform(base.origin_x+margin,base.origin_x+width-margin)),
                                float(rng.uniform(base.origin_y+margin,base.origin_y+height-margin)),size)
                mask = obstacle_mask(base,item)
                if np.any(mask & protected.astype(bool)):
                    continue
                expanded = cv2.dilate(mask.astype(np.uint8),kernel).astype(bool)
                if np.any(expanded & occupied):
                    continue
                candidate = GridMap(occupied | mask,base.resolution,base.origin_x,base.origin_y)
                if not _connected(candidate.free_mask(clearance),anchors,candidate):
                    continue
                occupied = candidate.occupied.copy()
                grid = candidate
                obstacles.append(item)
                break
    reachable = grid.reachable_mask(anchors[0],clearance)
    rows,cols = np.nonzero(reachable)
    if not len(rows):
        raise ValueError('No reachable cells available for waste')
    waste = []
    for identity in range(waste_count):
        for _ in range(max_attempts*4):
            index = int(rng.integers(len(rows)))
            x,y = grid.cell_to_world(int(rows[index]),int(cols[index]))
            radius = float(rng.uniform(.05,.12))
            if any(math.hypot(x-a[0],y-a[1]) < protected_radius+radius for a in anchors):
                continue
            if any(math.hypot(x-w.x,y-w.y) < radius+w.radius+.05 for w in waste):
                continue
            waste.append(WasteItem(identity,('plastic','glass','organic')[identity%3],x,y,radius))
            break
        else:
            raise ValueError('Cannot place the requested finite waste set safely')
    return World(grid,obstacles,waste,attempts)
