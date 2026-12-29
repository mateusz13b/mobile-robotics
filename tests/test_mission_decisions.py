"""Waste-centre collision does not imply the item cannot be collected."""

import math

import numpy as np
import pytest

from cleaner_app.robot.kinematics import Pose2D
from cleaner_app.world.grid import GridMap
from cleaner_app.world.generation import WasteItem
from cleaner_app.mission.selection import SelectionError, choose_target
from cleaner_app.mission.controller import MissionController
from cleaner_app.world.inventory import InventoryStore


def test_selects_reachable_approach_when_waste_centre_cannot_fit_robot():
    occupied=np.zeros((100,100),dtype=bool)
    occupied[:,0]=True
    occupied[[0,-1],:]=True
    occupied[:,-1]=True
    grid=GridMap(occupied,.05)
    waste=WasteItem(7,'glass',.20,2.5,.04)
    assert not grid.is_free(waste.x,waste.y,radius=.30)
    chosen=choose_target(grid,Pose2D(1.,2.5,0.),[waste],radius=.30,pickup_distance=.35)
    assert chosen.waste_id==7
    assert grid.is_free(*chosen.approach,radius=.30)
    assert math.dist(chosen.approach,(waste.x,waste.y))<=.25+1e-8


def test_excluded_target_cannot_be_selected_again():
    grid=GridMap(np.zeros((100,100),dtype=bool),.05)
    with pytest.raises(SelectionError):
        choose_target(grid,Pose2D(2.5,2.5,0.),[WasteItem(7,'glass',3.,2.5,.04)],excluded_ids=(7,))


def test_slow_computer_does_not_make_waste_unreachable():
    occupied=np.zeros((400,400),dtype=bool)
    occupied[:300,200]=True
    grid=GridMap(occupied,.02)
    items=[WasteItem(1,'glass',7.,1.,.04),WasteItem(2,'glass',7.,2.,.04)]
    chosen=choose_target(grid,Pose2D(1.,1.,0.),items,radius=.30,pickup_distance=.35,timeout=1e-6)
    assert chosen.waste_id in (1,2)


def test_mission_decisions_preserve_partial_final_return():
    ledger=InventoryStore([WasteItem(1,'plastic',1.1,1.,.03)],capacity=4,station=(1.,1.))
    ledger.update_robot(Pose2D(1.,1.,0.),0.,0.,0.,'auto')
    ledger.update_robot(Pose2D(1.,1.,0.),0.,0.,.25,'auto')
    machine=MissionController()
    machine.start()
    assert machine.next_decision(ledger.snapshot(),available_count=1)=='SELECTING'
    assert ledger.collect(1,'a',.25).success
    assert machine.next_decision(ledger.snapshot(),available_count=0)=='RETURNING'
    assert ledger.unload('b',.25).success
    assert machine.next_decision(ledger.snapshot(),available_count=0)=='COMPLETED'


def test_remaining_unreachable_waste_is_not_reported_as_completed():
    ledger=InventoryStore([WasteItem(1,'plastic',1.1,1.,.03)],station=(1.,1.))
    machine=MissionController()
    machine.start()
    assert machine.next_decision(ledger.snapshot(),available_count=0)=='BLOCKED'


def test_pause_stop_invalidate_in_flight_mission_tokens():
    machine=MissionController()
    assert not machine.running
    first=machine.start()
    assert machine.running and machine.generation==first
    machine.pause('manual control')
    assert not machine.running and machine.generation!=first
    second=machine.resume()
    assert machine.running and second!=first
    machine.stop('operator stop')
    assert not machine.running and machine.generation!=second
