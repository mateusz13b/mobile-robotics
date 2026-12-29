"""A metric occupancy grid; rows increase in world +Y, unlike PNG rows."""
from __future__ import annotations

import math
from dataclasses import dataclass, field

import cv2
import numpy as np


def planning_clearance(radius,resolution):
    """Shared search clearance, including tracking and arbitrary-cell offsets."""
    return radius+min(.02,2*resolution)+math.sqrt(2)*resolution/2


@dataclass
class GridMap:
    occupied: np.ndarray
    resolution: float
    origin_x: float = 0.0
    origin_y: float = 0.0
    _clearance: np.ndarray | None = field(default=None, init=False, repr=False)

    def __post_init__(self):
        if not math.isfinite(self.resolution) or self.resolution <= 0:
            raise ValueError('Map resolution must be a positive finite number')
        if not all(math.isfinite(v) for v in (self.origin_x, self.origin_y)):
            raise ValueError('Map origin must be finite')
        a = np.asarray(self.occupied)
        if a.ndim != 2 or not a.size:
            raise ValueError('Map must be a nonempty two-dimensional array')
        self.occupied = np.array(a, dtype=bool, copy=True)
        self.occupied.flags.writeable = False

    @classmethod
    def from_png(cls, filename, resolution=0.01, origin_x=0.0, origin_y=0.0):
        image = cv2.imread(str(filename), cv2.IMREAD_GRAYSCALE)
        if image is None:
            raise ValueError(f'Cannot load map: {filename}')
        return cls(np.flipud(image < 128), resolution, origin_x, origin_y)

    @property
    def shape(self):
        return self.occupied.shape

    def world_to_cell(self, x, y):
        if not math.isfinite(x) or not math.isfinite(y):
            raise ValueError('Coordinates must be finite')
        row = math.floor((y-self.origin_y)/self.resolution)
        col = math.floor((x-self.origin_x)/self.resolution)
        if row < 0 or col < 0 or row >= self.shape[0] or col >= self.shape[1]:
            raise ValueError(f'Point ({x:.3f}, {y:.3f}) is outside the map')
        return row, col

    def cell_to_world(self, row, col):
        if not (0 <= row < self.shape[0] and 0 <= col < self.shape[1]):
            raise ValueError('Cell is outside the map')
        return (self.origin_x+(col+0.5)*self.resolution,
                self.origin_y+(row+0.5)*self.resolution)

    @property
    def clearance(self):
        if self._clearance is None:
            free = np.pad((~self.occupied).astype(np.uint8), 1)
            distance = cv2.distanceTransform(free, cv2.DIST_L2, cv2.DIST_MASK_PRECISE)[1:-1, 1:-1]
            # Distances are to pixel centres. This subtraction conservatively covers
            # the occupied square cells, including their corners and map boundary.
            self._clearance = np.maximum(0., distance*self.resolution - math.sqrt(2)*self.resolution/2)
            self._clearance.flags.writeable = False
        return self._clearance

    def free_mask(self, radius=0.0):
        if not math.isfinite(radius) or radius < 0:
            raise ValueError('Footprint radius must be finite and nonnegative')
        return (~self.occupied) & (self.clearance > radius)

    def is_free(self, x, y, radius=0.0):
        if not math.isfinite(radius) or radius < 0:
            raise ValueError('Footprint radius must be finite and nonnegative')
        try:
            row, col = self.world_to_cell(x, y)
        except ValueError:
            return False
        # Account for the query point's displacement from the tested cell centre.
        cx, cy = self.cell_to_world(row, col)
        return not self.occupied[row, col] and self.clearance[row, col] > radius + math.hypot(x-cx, y-cy)

    def reachable_mask(self, start, radius=0.0):
        row, col = self.world_to_cell(*start)
        free = self.free_mask(radius).astype(np.uint8)
        if not free[row, col]:
            raise ValueError('Start is not free for the configured footprint')
        _, labels = cv2.connectedComponents(free, connectivity=4)
        return labels == labels[row, col]

    def segment_is_free(self, start, end, radius=0.0):
        if not math.isfinite(radius) or radius < 0:
            raise ValueError('Footprint radius must be finite and nonnegative')
        if not all(math.isfinite(v) for v in (*start,*end)):
            return False
        length = math.hypot(end[0]-start[0], end[1]-start[1])
        steps = max(1, math.ceil(length/(self.resolution/2)))
        x=np.linspace(start[0],end[0],steps+1)
        y=np.linspace(start[1],end[1],steps+1)
        rows=np.floor((y-self.origin_y)/self.resolution).astype(np.int64)
        cols=np.floor((x-self.origin_x)/self.resolution).astype(np.int64)
        if np.any(rows<0) or np.any(cols<0) or np.any(rows>=self.shape[0]) or np.any(cols>=self.shape[1]):
            return False
        cx=self.origin_x+(cols+.5)*self.resolution
        cy=self.origin_y+(rows+.5)*self.resolution
        return bool(np.all((~self.occupied[rows,cols]) &
                           (self.clearance[rows,cols] > radius+np.hypot(x-cx,y-cy))))
