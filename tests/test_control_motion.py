"""Independent safety contracts for manual/auto arbitration and robot motion."""

import math

import numpy as np
import pytest

from cleaner_app.control.follower import PathFollower
from cleaner_app.control.mux import CommandMux
from cleaner_app.robot.kinematics import Pose2D, Twist2D, simulate_step
from cleaner_app.world.grid import GridMap


def assert_stopped(command):
    assert command.linear == pytest.approx(0.0)
    assert command.angular == pytest.approx(0.0)


def test_mux_selects_one_source_clamps_speed_and_expires_commands():
    mux = CommandMux(timeout=0.3, initial_mode='auto', max_linear=0.6, max_angular=1.5)
    mux.update('auto', 4.0, -20.0, now=10.0)
    command = mux.output(now=10.05)
    assert command.linear == pytest.approx(0.6)
    assert command.angular == pytest.approx(-1.5)
    mux.update('manual', -0.3, 0.4, now=10.1)
    command = mux.output(now=10.15)
    assert command.linear == pytest.approx(0.6)
    assert command.angular == pytest.approx(-1.5)
    assert_stopped(mux.output(now=10.5))


def test_mode_transition_clears_old_commands():
    mux = CommandMux(initial_mode='auto')
    mux.update('auto', 0.4, 0.2, now=10.0)
    mux.set_mode('manual')
    assert_stopped(mux.output(now=10.05))
    mux.update('manual', -0.2, 0.1, now=10.1)
    assert mux.output(now=10.15).linear == pytest.approx(-0.2)
    mux.set_mode('auto')
    assert_stopped(mux.output(now=10.2))


def test_stop_is_latched_until_an_explicit_mode_change():
    mux = CommandMux(initial_mode='auto')
    mux.update('auto', 0.4, 0.2, now=10.0)
    mux.stop()
    mux.update('auto', 0.5, 0.5, now=10.1)
    mux.update('manual', 0.5, 0.5, now=10.1)
    assert_stopped(mux.output(now=10.15))
    mux.set_mode('auto')
    assert_stopped(mux.output(now=10.2))
    mux.update('auto', 0.2, 0.0, now=10.25)
    assert mux.output(now=10.3).linear == pytest.approx(0.2)


@pytest.mark.parametrize('bad_mode', ['', 'automatic', 'AUTO', 'random'])
def test_mux_rejects_unknown_modes(bad_mode):
    mux = CommandMux()
    with pytest.raises(ValueError):
        mux.set_mode(bad_mode)


def test_mux_rejects_unknown_source():
    mux = CommandMux()
    with pytest.raises(ValueError):
        mux.update('unknown', 0.1, 0.0, now=1.0)


@pytest.mark.parametrize('linear,angular', [(math.nan,0.0),(math.inf,0.0),(0.0,-math.inf)])
def test_nonfinite_commands_never_reach_the_robot(linear, angular):
    mux = CommandMux(initial_mode='auto')
    try:
        mux.update('auto', linear, angular, now=1.0)
    except ValueError:
        pass
    command = mux.output(now=1.1)
    assert math.isfinite(command.linear) and math.isfinite(command.angular)
    assert_stopped(command)


def test_large_integration_step_cannot_tunnel_through_a_wall():
    occupied = np.zeros((100, 100), dtype=bool)
    occupied[:, 50] = True
    grid = GridMap(occupied, resolution=0.1)
    pose = Pose2D(4.0, 5.0, 0.0)
    result = simulate_step(pose, Twist2D(2.0, 0.0), 1.0, grid, radius=0.25)
    assert result.x <= 4.75 + 1e-8
    assert result.y == pytest.approx(5.0)
    assert grid.is_free(result.x, result.y, radius=0.25)


def test_robot_cannot_leave_map_with_its_footprint():
    grid = GridMap(np.zeros((100,100),dtype=bool),0.1)
    result = simulate_step(Pose2D(0.5,5.0,math.pi),Twist2D(2.0,0.0),1.0,grid,radius=0.25)
    assert result.x >= 0.25 - 1e-8
    assert grid.is_free(result.x,result.y,radius=0.25)


def test_in_place_turn_uses_radians_and_normalizes_heading():
    grid = GridMap(np.zeros((100,100),dtype=bool),0.1)
    result = simulate_step(Pose2D(5.0,5.0,math.pi-0.1),Twist2D(0.0,0.5),1.0,grid,radius=0.25)
    assert result.x == pytest.approx(5.0)
    assert result.y == pytest.approx(5.0)
    assert math.atan2(math.sin(result.yaw),math.cos(result.yaw)) == pytest.approx(-math.pi+0.4)
    assert -math.pi <= result.yaw <= math.pi


def test_path_follower_is_bounded_and_stops_at_goal():
    follower = PathFollower(max_linear=0.6,max_angular=1.5,tolerance=0.08)
    follower.set_path([(1.0,1.0),(2.0,1.0)])
    for pose in [Pose2D(1.0,1.0,0.0),Pose2D(1.0,1.0,math.pi),Pose2D(1.0,1.0,-math.pi/2)]:
        command = follower.command(pose)
        assert math.isfinite(command.linear) and math.isfinite(command.angular)
        assert abs(command.linear) <= 0.6
        assert abs(command.angular) <= 1.5
    assert_stopped(follower.command(Pose2D(2.0,1.0,0.0)))
    assert follower.done


def test_cancelled_follower_cannot_resume_old_path():
    follower = PathFollower()
    follower.set_path([(1.0,1.0),(2.0,1.0)])
    follower.cancel()
    assert_stopped(follower.command(Pose2D(1.0,1.0,0.0)))


def test_follower_uses_shortest_turn_across_angle_wrap():
    follower = PathFollower(max_angular=1.5)
    follower.set_path([(5.0,5.0),(4.0,4.99)])
    command = follower.command(Pose2D(5.0,5.0,math.pi-0.1))
    assert 0.0 < command.angular < 0.5



def test_planner_and_follower_complete_a_detour_without_collision():
    from cleaner_app.planning.astar import plan_path
    occupied=np.zeros((100,100),dtype=bool)
    occupied[[0,-1],:]=True
    occupied[:,[0,-1]]=True
    occupied[1:75,48:53]=True
    grid=GridMap(occupied,.1)
    start,goal=(2.05,3.05),(7.05,3.05)
    result=plan_path(grid,start,goal,radius=.30)
    follower=PathFollower(max_linear=.6,max_angular=1.5,tolerance=.08)
    follower.set_path(result.path)
    pose=Pose2D(*start,math.pi)
    for _ in range(4000):
        command=follower.command(pose)
        pose=simulate_step(pose,command,.05,grid,radius=.25)
        assert grid.is_free(pose.x,pose.y,radius=.25)
        if follower.done:
            break
    assert follower.done,'Controller stalled on its own planned route'
    assert math.hypot(pose.x-goal[0],pose.y-goal[1])<=.08


def test_actual_house_route_to_far_goal_finishes_without_stalling():
    from pathlib import Path
    from cleaner_app.planning.astar import plan_path
    from cleaner_app.world.generation import generate_world
    image=Path(__file__).resolve().parents[1]/'src'/'cleaner_bringup'/'maps'/'house.png'
    base=GridMap.from_png(image,resolution=.01)
    world=generate_world(base,seed=42,anchors=((2.5,4.5),),waste_count=10)
    from cleaner_app.world.grid import planning_clearance
    start=(2.5,4.5)
    # The generator deliberately changes placements when clearance rules change.
    # Select a nearby valid far goal rather than requiring an occupied coordinate.
    safe=world.grid.free_mask(planning_clearance(.30,.01))
    candidates=np.argwhere(safe)
    xs=(candidates[:,1]+.5)*.01
    ys=(candidates[:,0]+.5)*.01
    distances=(xs-5.)**2+(ys-5.)**2
    index=int(np.argmin(distances))
    assert distances[index]<=1.0
    goal=world.grid.cell_to_world(*candidates[index])
    assert math.dist(start,goal)>2.0
    route=plan_path(world.grid,start,goal,radius=.30)
    follower=PathFollower(max_linear=.6,max_angular=1.5,tolerance=.08)
    follower.set_path(route.path)
    pose=Pose2D(*start,0.0)
    for _ in range(6000):
        command=follower.command(pose)
        pose=simulate_step(pose,command,.05,world.grid,radius=.30)
        assert world.grid.is_free(pose.x,pose.y,radius=.30)
        if follower.done:
            break
    assert follower.done, f'House-route stall: pose={pose}, waypoint={follower.index}, path={route.path}'
    assert math.hypot(pose.x-goal[0],pose.y-goal[1])<=.08
