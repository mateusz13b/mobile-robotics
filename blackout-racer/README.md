# Blackout Racer

The lights went out on a race track the robot has never seen. No map, no camera, only a lidar:
drive as fast as possible and touch nothing.

**Status:** the robot, a first dark track and keyboard driving work. The autopilot comes next.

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

`headless:=true` runs the simulation without windows.

## Packages

| Package | Contents |
| --- | --- |
| `racer_core` | Algorithms in plain C++ without ROS, unit tested |
| `racer_nodes` | ROS 2 nodes around them |
| `racer_sim` | Track, launch files and the driving test |

## Test

```bash
colcon test && colcon test-result --verbose
```
