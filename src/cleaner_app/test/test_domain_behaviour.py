"""Package-local behavioural tests; repository tests are reviewed independently."""
import math

import numpy as np
import pytest

from cleaner_app.control.follower import PathFollower
from cleaner_app.control.mux import CommandMux
from cleaner_app.planning.astar import plan_path
from cleaner_app.robot.kinematics import Pose2D, Twist2D, simulate_step
from cleaner_app.world.grid import GridMap


def open_grid():
    occupied=np.zeros((100,100),bool)
    occupied[[0,-1],:]=True
    occupied[:,[0,-1]]=True
    return occupied


def test_motion_cannot_tunnel_through_a_thin_wall():
    occupied=open_grid(); occupied[:,50]=True
    grid=GridMap(occupied,.1)
    result=simulate_step(Pose2D(3.,5.),Twist2D(10.,0.),1.,grid,.25)
    assert 3. < result.x < 4.75
    assert grid.is_free(result.x,result.y,.25)


def test_manual_transition_cannot_resume_old_auto_command():
    mux=CommandMux()
    mux.update('auto',.5,0.,0.)
    assert mux.output(.1).linear==.5
    mux.set_mode('manual')
    assert mux.output(.1)==Twist2D()
    mux.update('auto',.6,0.,.11)
    assert mux.output(.12)==Twist2D()
    mux.update('manual',-.3,0.,.13)
    assert mux.output(.2).linear==-.3
    mux.stop(); mux.update('manual',.5,0.,.21)
    assert mux.output(.22)==Twist2D()
    mux.set_mode('auto')
    assert mux.output(.23)==Twist2D()


def test_follower_turns_before_translating_and_finishes():
    follower=PathFollower()
    follower.set_path([(2.,2.),(2.,3.)])
    command=follower.command(Pose2D(2.,2.,0.))
    assert command.linear==0 and 0<command.angular<=1.5
    command=follower.command(Pose2D(2.,2.,math.pi/2))
    assert 0<command.linear<=.6
    assert follower.command(Pose2D(2.,3.,math.pi/2))==Twist2D()
    assert follower.done


def test_continuous_planned_segments_do_not_clip_wall_corner():
    occupied=open_grid(); occupied[1:75,48:53]=True
    grid=GridMap(occupied,.1)
    result=plan_path(grid,(2.05,3.05),(7.05,3.05),radius=.30)
    assert result.path[0]==(2.05,3.05)
    assert result.path[-1]==(7.05,3.05)
    assert all(grid.segment_is_free(a,b,.30) for a,b in zip(result.path,result.path[1:]))


def test_nonfinite_command_is_rejected():
    mux=CommandMux()
    with pytest.raises(ValueError):
        mux.update('auto',math.nan,0.,0.)
