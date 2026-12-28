# Blackout Racer

The lights went out on a race track the robot has never seen. No map, no camera, only a lidar:
drive as fast as possible and touch nothing.

**Status:** a safety gate keeps the robot off walls and pillars at 3 m/s whoever drives. A simple autopilot
laps empty tracks but gets stuck at pillars. Follow the Gap, which should pass them, comes next.

## Run

Needs Ubuntu 24.04 with ROS 2 Jazzy. From the workspace that holds this repository in `src/`:

```bash
rosdep install --from-paths src --ignore-src -y
colcon build --symlink-install && source install/setup.bash
ros2 launch racer_sim race.launch.py
```

Drive from a second terminal:

```bash
source install/setup.bash
ros2 run racer_nodes wasd_teleop
```

`W`/`S` change the speed and keep it, `A`/`D` steer while pressed, `Space` stops, `Q` quits.

`seed:=7` replaces the first track with random track number 7. `headless:=true` runs the simulation without windows, `gate:=false` leaves out the safety gate.

## Tracks

![Twelve generated tracks](docs/tracks.png)

The same seed always gives the same track: a closed corridor 30 to 60 m long and 1.6 to 2.2 m wide, with
bends both ways. Pillars stand in it every 4 to 7 m, each with at least 0.75 m free on one side; the
robot is 0.38 m wide. `pillars:=false` leaves them out and keeps the walls. `ros2 run racer_sim make_track --seed 7` writes the world and its centreline to files.

Seeds 0 to 999 are for tuning. Seeds 1000 to 1019 are the final exam and stay unseen until then, so
the results will not come from tracks the driver was tuned on.

## Autopilots

**Wall follower** (`driver:=wall`), the simple driver that others must beat. Two lidar beams, one square to
the robot and one 45 degrees ahead, give the distance to the right wall and the angle to it. The robot
steers along the arc that puts it 0.7 m from the wall a little further on, and slows down in tight bends.

```bash
ros2 launch racer_sim race.launch.py seed:=7 driver:=wall
```

One lap from a standing start on each of 15 tuning tracks at up to 3 m/s:

| Track | Finished | Touches | Average speed | Closest approach |
| --- | --- | --- | --- | --- |
| without pillars (`pillars:=false`) | 15 of 15 | 0 | 2.07 to 2.57 m/s | 30 cm |
| with pillars | 0 of 15 | 0 | - | 5.2 cm |

It watches the wall and not the way ahead, so it drives up to a pillar and the safety gate holds it there.
Speed is measured along the centreline, so cutting a bend counts as faster than the robot really drives.

## Safety gate

`cmd_vel_request` (keyboard, later the autopilot) → `safety_gate` → `cmd_vel` (motors)

Fifty times a second the gate plays the motion forward: the previous command until the new one takes
effect, then the new command for a moment, then full braking. If the robot's outline would come closer than
5 cm to any lidar point on the way, the command is slowed down along the same curve until it fits.

- **Why not a simple "stop if something is near" zone?** It either stops too late at 3 m/s or blocks slow
  driving close to walls. It also misses a corner of the robot swinging into a wall during a turn.
- **Why full braking in every check?** The way to stop was already proven safe one step earlier, so there is
  always a way out.
- **No data, no driving.** The robot stops when the lidar, the odometry or the driver goes silent.

Measured in Gazebo by the robot's true pose and the known walls, not by the lidar:

| Runs | Gate | Crashes | Closest approach |
| --- | --- | --- | --- |
| 34 at a wall at 3 m/s, some in reverse | on | 0 | 5.4 cm |
| 22 at a pillar at 3 m/s, some in reverse | on | 0 | 5.7 cm |
| 48 with random start, speed and turn | on | 0 | 5.8 cm |
| 10 of all kinds | off | 9 | contact |

**What 3 m/s uncovered.** With a driver who changes the command wildly, the unit test came within 1 cm of a
wall instead of 5. The gate assumed that the robot keeps its speed until a new command takes effect, but it is
still speeding up on the previous one. Now the gate counts on that command too, and twelve such drivers all
stay more than 3 cm away.

**Limits:** obstacles are assumed to stand still between two scans, and only what crosses the lidar's plane,
21 cm above the floor, is seen.

## Packages

| Package | Contents |
| --- | --- |
| `racer_core` | Algorithms in plain C++ without ROS, unit tested |
| `racer_nodes` | ROS 2 nodes around them |
| `racer_sim` | Tracks and their generator, launch files, the driving test and the crash test |

## Test

```bash
colcon test && colcon test-result --verbose
```

Three laps on another track, a longer crash test, and crash runs without the gate (from the repository root):

```bash
SEED=3 LAPS=3 launch_test blackout-racer/racer_sim/test/test_laps.py
RUNS=13 SEED=51 launch_test blackout-racer/racer_sim/test/test_no_crash.py
RUNS=10 SEED=51 GATE=false launch_test blackout-racer/racer_sim/test/test_no_crash.py
```
