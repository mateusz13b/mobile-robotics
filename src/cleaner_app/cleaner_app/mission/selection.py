"""Choose pickup poses with bounded planning rather than blindly targeting centres."""
from dataclasses import dataclass
import math
import time

import numpy as np

from cleaner_app.planning.astar import PlanningError, plan_path
from cleaner_app.world.grid import planning_clearance


class SelectionError(ValueError):
    pass


@dataclass(frozen=True)
class Target:
    waste_id: int
    approach: tuple
    pathdistance: float


def choose_target(grid,pose,waste,excluded_ids=(),radius=.30,pickup_distance=.35,
                  max_plans=30,timeout=6.):
    if max_plans<1 or timeout<=0:
        raise ValueError('Selection budgets must be positive')
    deadline=time.monotonic()+timeout
    start=(pose.x,pose.y)
    search_radius=planning_clearance(radius,grid.resolution)
    reachable=grid.reachable_mask(start,search_radius)
    free=grid.free_mask(search_radius)&reachable
    excluded=set(excluded_ids); best=None; attempts=0
    # Euclidean distance is a lower bound. Once it exceeds the best actual path
    # cost (including the approach allowance), later items cannot improve it.
    items=sorted((w for w in waste if w.id not in excluded),
                 key=lambda w:(math.hypot(w.x-pose.x,w.y-pose.y),w.id))
    approach_limit=min(.25,pickup_distance-.09)
    if approach_limit<=0:
        raise ValueError('Pickup distance is too small for navigation tolerance')
    for item in items:
        if best and math.hypot(item.x-pose.x,item.y-pose.y)-approach_limit>=best.pathdistance:
            break
        # The budget limits the search for something nearer, not for the first target: a slow
        # computer must not make rubbish look unreachable.
        if best and (attempts>=max_plans or time.monotonic()>=deadline):
            break
        row,col=grid.world_to_cell(item.x,item.y)
        cells=math.ceil(approach_limit/grid.resolution)
        r0,r1=max(0,row-cells),min(grid.shape[0],row+cells+1)
        c0,c1=max(0,col-cells),min(grid.shape[1],col+cells+1)
        rows,cols=np.nonzero(free[r0:r1,c0:c1]); rows+=r0; cols+=c0
        candidates=[]
        for r,c in zip(rows,cols):
            point=grid.cell_to_world(int(r),int(c))
            if math.hypot(point[0]-item.x,point[1]-item.y)<=approach_limit:
                candidates.append(point)
        # A few spatially distinct approaches suffice for a circular pickup zone;
        # all must be connected and are individually footprint-planned.
        candidates.sort(key=lambda p:(math.dist(start,p),math.dist((item.x,item.y),p)))
        selected=[]
        if grid.is_free(item.x,item.y,search_radius): selected.append((item.x,item.y))
        for point in candidates:
            if all(math.dist(point,other)>=.10 for other in selected): selected.append(point)
            if len(selected)>=3: break
        for point in selected:
            attempts+=1
            limit=max(.02,min(2.,deadline-time.monotonic())) if best else 60.
            try:
                route=plan_path(grid,start,point,radius,grid.occupied.size,limit)
            except PlanningError:
                continue
            candidate=Target(item.id,point,route.distance)
            if best is None or (candidate.pathdistance,candidate.waste_id)<(best.pathdistance,best.waste_id):
                best=candidate
            break  # The other approaches to this item are hardly shorter.
    if best is None:
        raise SelectionError('No reachable pickup approach found within the planning budget')
    return best
