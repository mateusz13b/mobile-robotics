from __future__ import annotations

from dataclasses import dataclass
import heapq
import math
import time
from cleaner_app.world.grid import planning_clearance


class PlanningError(ValueError):
    """A target is invalid, unreachable, or exceeds the planning budget."""


@dataclass(frozen=True)
class PlanResult:
    path: list[tuple[float, float]]
    distance: float
    expanded: int


def _straighten(grid, points, radius):
    """Replace runs of points by straight lines the robot can drive.

    A binary search for a far visible point needs few checks per line, so the whole path is
    straightened however long it is. Every line is checked with the footprint. The radius should
    keep the tracking reserve, or a line could hug a wall.
    """
    path, index = [points[0]], 0
    while index < len(points)-1:
        visible, hidden = index+1, len(points)
        step = 1
        while visible+step < hidden:
            if grid.segment_is_free(points[index],points[visible+step],radius):
                visible += step
                step = min(2*step,max(1,(hidden-visible)//2))
            else:
                hidden = visible+step
                step = max(1,(hidden-visible)//2)
        path.append(points[visible])
        index = visible
    return path


def plan_path(grid, start, goal, radius=0.30, max_expansions=400000, timeout=3.0):
    if max_expansions < 1 or timeout <= 0 or not math.isfinite(timeout):
        raise ValueError('Planning budgets must be positive')
    try:
        first, last = grid.world_to_cell(*start), grid.world_to_cell(*goal)
    except ValueError as exc:
        raise PlanningError(str(exc)) from exc
    # is_free() covers the displacement of an arbitrary point from a cell
    # centre. Inflate the search lattice by that maximum displacement too,
    # ensuring an entire straight/diagonal transition is safe, not just its ends.
    free = grid.free_mask(planning_clearance(radius,grid.resolution))
    if not grid.is_free(*start, radius) or not free[first]:
        raise PlanningError('Start is occupied or lacks footprint clearance')
    if not grid.is_free(*goal, radius) or not free[last]:
        raise PlanningError('Goal is occupied or lacks footprint clearance')
    if first == last:
        if not grid.segment_is_free(start, goal, radius):
            raise PlanningError('Goal cannot be approached safely')
        return PlanResult([tuple(start), tuple(goal)], math.dist(start, goal), 0)
    deadline = time.monotonic()+timeout
    frontier = [(math.dist(first, last), 0.0, first)]
    costs, parent = {first: 0.0}, {}
    closed = set()
    expanded = 0
    height, width = grid.shape
    directions = ((-1,0,1.), (1,0,1.), (0,-1,1.), (0,1,1.),
                  (-1,-1,math.sqrt(2)), (-1,1,math.sqrt(2)),
                  (1,-1,math.sqrt(2)), (1,1,math.sqrt(2)))
    while frontier:
        if expanded >= max_expansions or time.monotonic() > deadline:
            raise PlanningError('Planning budget exceeded')
        _, cost, cell = heapq.heappop(frontier)
        if cell in closed:
            continue
        closed.add(cell)
        expanded += 1
        if cell == last:
            cells = [cell]
            while cell in parent:
                cell = parent[cell]
                cells.append(cell)
            points = [grid.cell_to_world(*c) for c in reversed(cells)]
            # Keep the actual pose and requested goal rather than snapping either
            # to an arbitrary cell corner. End segments are collision checked.
            if grid.segment_is_free(start, points[0], radius):
                points.insert(0, tuple(start))
            else:
                raise PlanningError('Start cannot safely join the grid route')
            if grid.segment_is_free(points[-1], goal, radius):
                points.append(tuple(goal))
            else:
                raise PlanningError('Goal final approach lacks clearance')
            # Compress only straight lattice runs. No unsafe line-of-sight cuts.
            reduced = [points[0]]
            for i in range(1, len(points)-1):
                a, b, c = reduced[-1], points[i], points[i+1]
                cross = (b[0]-a[0])*(c[1]-b[1])-(b[1]-a[1])*(c[0]-b[0])
                if abs(cross) > 1e-10:
                    reduced.append(b)
            reduced.append(points[-1])
            if not all(grid.segment_is_free(a,b,radius) for a,b in zip(reduced,reduced[1:])):
                raise PlanningError('Route segment lacks continuous footprint clearance')
            smoothed = _straighten(grid,reduced,radius+min(.02,2*grid.resolution))
            return PlanResult(smoothed, sum(math.dist(a,b) for a,b in zip(smoothed,smoothed[1:])), expanded)
        row, col = cell
        for dr, dc, step in directions:
            nr, nc = row+dr, col+dc
            nxt = nr, nc
            if not (0 <= nr < height and 0 <= nc < width) or not free[nxt]:
                continue
            if dr and dc and (not free[row+dr,col] or not free[row,col+dc]):
                continue
            new_cost = cost+step
            if new_cost < costs.get(nxt, math.inf):
                parent[nxt] = cell
                costs[nxt] = new_cost
                heapq.heappush(frontier, (new_cost+math.dist(nxt,last), new_cost,nxt))
    raise PlanningError('Goal is unreachable for the robot footprint')
