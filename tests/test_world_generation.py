"""Placement properties checked geometrically and by an independent flood fill."""

from collections import deque
import math

import numpy as np
import pytest

from cleaner_app.world.generation import generate_world
from cleaner_app.world.grid import GridMap


def base_grid():
    occupied = np.zeros((200,200), dtype=bool)
    occupied[[0,-1],:] = True
    occupied[:,[0,-1]] = True
    return GridMap(occupied, resolution=0.05)


def connected_count(mask):
    pending = set(map(tuple,np.argwhere(mask)))
    components = 0
    while pending:
        components += 1
        queue = deque([pending.pop()])
        while queue:
            row,col = queue.popleft()
            for nxt in [(row-1,col),(row+1,col),(row,col-1),(row,col+1)]:
                if nxt in pending:
                    pending.remove(nxt)
                    queue.append(nxt)
    return components


def gap_between(a,b):
    """Signed edge separation for the public circle/square obstacle geometry."""
    if a.kind == 'table' and b.kind == 'table':
        return math.hypot(a.x-b.x,a.y-b.y)-a.size-b.size
    if a.kind == 'cabinet' and b.kind == 'cabinet':
        half=(a.size+b.size)/2
        return math.hypot(max(abs(a.x-b.x)-half,0),max(abs(a.y-b.y)-half,0))
    if a.kind == 'cabinet':
        square,circle=a,b
    else:
        square,circle=b,a
    dx=max(abs(circle.x-square.x)-square.size/2,0)
    dy=max(abs(circle.y-square.y)-square.size/2,0)
    return math.hypot(dx,dy)-circle.size


def signature(world):
    return [(o.kind,o.x,o.y,o.size) for o in world.obstacles], [
        (w.id,w.kind,w.x,w.y,w.radius) for w in world.waste]


@pytest.mark.parametrize('seed',[0,1,2,7,42])
def test_generated_objects_are_disjoint_and_robot_space_stays_connected(seed):
    base=base_grid()
    anchors=((1.5,1.5),(2.5,1.5))
    world=generate_world(base,seed=seed,num_cabinets=4,num_tables=4,waste_count=12,
                         anchors=anchors,protected_radius=0.6,max_attempts=150)
    assert len(world.obstacles)==8
    assert len(world.waste)==12
    assert len({w.id for w in world.waste})==12
    for index,obj in enumerate(world.obstacles):
        assert obj.kind in {'cabinet','table'}
        extent=obj.size/2 if obj.kind=='cabinet' else obj.size
        assert min(obj.x-extent,obj.y-extent,10.0-obj.x-extent,10.0-obj.y-extent)>=0.15-1e-8
        for other in world.obstacles[index+1:]:
            # Rasterization may add less than one cell to each footprint.
            assert gap_between(obj,other)>=0.15-0.05
        for x,y in anchors:
            if obj.kind=='table':
                gap=math.hypot(obj.x-x,obj.y-y)-obj.size
            else:
                gap=math.hypot(max(abs(obj.x-x)-obj.size/2,0),max(abs(obj.y-y)-obj.size/2,0))
            assert gap>=0.6-0.05
    safe=world.grid.free_mask(radius=0.30)
    assert connected_count(safe)==1
    for x,y in anchors:
        row,col=world.grid.world_to_cell(x,y)
        assert safe[row,col]
    for item in world.waste:
        assert world.grid.is_free(item.x,item.y,radius=item.radius)
    assert np.array_equal(base.occupied,base_grid().occupied), 'generation mutated the input map'


def test_generation_is_reproducible_including_garbage():
    kwargs=dict(seed=42,num_cabinets=2,num_tables=2,waste_count=8,
                anchors=((1.5,1.5),),max_attempts=100)
    first=generate_world(base_grid(),**kwargs)
    second=generate_world(base_grid(),**kwargs)
    assert signature(first)==signature(second)
    assert np.array_equal(first.grid.occupied,second.grid.occupied)


def test_generation_has_an_attempt_limit_when_space_is_saturated():
    world=generate_world(base_grid(),seed=3,num_cabinets=20,num_tables=20,waste_count=0,
                         anchors=((1.5,1.5),),max_attempts=1)
    assert world.attempts<=40
    assert len(world.obstacles)<=40


def test_completely_blocked_base_is_rejected():
    base=GridMap(np.ones((100,100),dtype=bool),0.05)
    with pytest.raises(ValueError):
        generate_world(base,num_cabinets=1,num_tables=1,waste_count=0,
                       anchors=((1.5,1.5),),max_attempts=1)
