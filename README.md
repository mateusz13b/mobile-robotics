# Autonomous Cleaner

[![ROS 2 Humble](https://github.com/mateusz13b/mobile-robotics/actions/workflows/ci.yml/badge.svg?branch=cleanup-robot)](https://github.com/mateusz13b/mobile-robotics/actions/workflows/ci.yml?query=branch%3Acleanup-robot)

A vacuum robot cleans a furnished house by itself. It knows the floor plan and where the rubbish lies, holds four
items at most, and brings them to its station until nothing is left.

![The robot drives from item to item and empties its container at the station](docs/cleaning.gif)

*One whole mission, ten times faster than real time. Red: the robot. Orange: rubbish. Green: the station.*

**Result:** 20 of 20 differently furnished houses cleaned completely, ten items each, without touching anything and
without help. A house takes 3 min 42 s, the longest took 5 min 13 s.

- **Own A\* planner** on a grid of 1 cm cells that keeps the whole robot away from walls and furniture.
- **A mission that can be trusted:** take over by hand or press stop at any moment. It never drives on by itself
  afterwards; it waits for `resume`.
- **Books that add up:** the world, not the robot, decides whether an item was picked up. Asking twice does not count twice.

Python, ROS 2 Humble, RViz. The algorithms have no ROS in them and are unit tested.

**Contents:** [Results](#results) · [How it works](#how-it-works) · [Run](#run) · [Limits](#limits) ·
[Packages](#packages) · [Test](#test)

## Results

| Houses 100 to 119 | |
| --- | --- |
| Cleaned completely | **20 of 20**, 200 of 200 items |
| Time, median (longest) | 222 s (313 s) |
| Way, median | 71 m |
| Closest to a wall or furniture | 6.8 cm |
| Rubbish skipped | none |

These houses were not used while the robot was being improved; the goal, all 20 clean, was set before. They were cleaned
once, with commit `471a5b2`; [houses.csv](docs/houses.csv) lists every one.

A house is **clean** when all ten items are unloaded at the station, none was skipped and the robot touched nothing.
The furniture and the rubbish stand somewhere else in every house; the walls are the same. Repeat it with:

```bash
python3 scripts/series.py --seeds 100-119 --parallel 10
```

**What the first series showed.** In an empty test room everything had worked. In a furnished house only 2 of 6 missions
ended within 8 minutes:

- Long routes were only partly straightened, because a limit on that work ran out. The robot stopped at up to 164 points
  of a route, and 7 m took 142 s. Now the whole route is straightened and the same item takes 27 s.
- A slow computer made rubbish "unreachable", because planning ran out of time. The first route now gets the time it needs.
- Goals sent while navigation was still starting were refused, and the mission blamed the rubbish. Now it tries again.

Each of the three has a test that fails on the old code.

## How it works

```mermaid
flowchart LR
  world[World: map, rubbish, container] -- what is left --> mission[Mission]
  mission -- goal --> navigation[Navigation: A* and path following]
  mission -- collect, unload --> world
  navigation -- wanted speed --> mux[Command mux]
  keys[Keyboard] -- wanted speed --> mux
  mux -- one speed --> robot[Robot simulation]
  robot -- odometry --> navigation
```

1. **Choose.** The mission takes the item with the shortest route, not the nearest one through a wall.
2. **Plan.** A\* finds a route for a disk of 0.30 m, 5 cm more than the robot. The route is then pulled straight, and every
   line is checked against the map again.
3. **Drive.** The robot turns towards the next point, drives and corrects its heading 20 times a second.
4. **Collect.** The world accepts a pickup only from a robot that stands still, is close enough and has room.
5. **Unload.** With four items on board, or when nothing is left, it returns to the station.

More in [architecture](docs/architecture.md) and [the mission](docs/mission.md).

## Run

Needs Ubuntu 22.04 with ROS 2 Humble. It also runs in WSL 2 on Windows ([шаги на русском](docs/quickstart-ru.md)).

```bash
mkdir -p ~/cleaner_ws/src && cd ~/cleaner_ws
git clone -b cleanup-robot https://github.com/mateusz13b/mobile-robotics.git src/mobile-robotics
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src -y
colcon build && source install/setup.bash
ros2 launch cleaner_bringup cleaning.launch.py seed:=7
```

RViz shows the mission of the film above. Interrupt it from a second terminal:

```bash
source ~/cleaner_ws/install/setup.bash
ros2 service call /mission/pause std_srvs/srv/Trigger
ros2 service call /mission/resume std_srvs/srv/Trigger
ros2 run cleaner_app teleop  # W, A, S and D drive; X stops; U gives control back, then resume
```

`seed:=8` takes another house, `rviz:=false` leaves out the window. `demo.launch.py` starts without a mission: send the
robot anywhere with **2D Goal Pose** in RViz.

## Limits

- The robot is told where the rubbish is. It has no sensors and does not search.
- The simulation moves the robot exactly as commanded. There is no slip, no inertia and no error in its position.
- Nothing else moves. If something blocked the way, the robot would stop and not drive around it.
- The nearest item first is simple, not the shortest tour.

## Packages

| Package | Contents |
| --- | --- |
| `src/cleaner_app` | The algorithms in plain Python and the ROS 2 nodes around them |
| `src/cleaner_interfaces` | Messages, services and the navigation action |
| `src/cleaner_description` | The robot model (URDF) |
| `src/cleaner_bringup` | Launch files, settings, RViz view and the floor plan |
| `scripts/` | Series of houses, film, floor plan and helpers for Windows |

## Test

```bash
PYTHONPATH=src/cleaner_app python3 -m pytest -q tests src/cleaner_app/test -m 'not ros'
RUN_ROS_TESTS=1 python3 -m pytest -q tests -m ros  # after building and sourcing the workspace
```

The second line includes a whole mission that is interrupted by hand and by stop. GitHub runs both at every push.
