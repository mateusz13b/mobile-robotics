# Kidnapped Robot

[![ROS 2 Jazzy](https://github.com/mateusz13b/mobile-robotics/actions/workflows/jazzy.yml/badge.svg?branch=kidnapped-robot)](https://github.com/mateusz13b/mobile-robotics/actions/workflows/jazzy.yml?query=branch%3Akidnapped-robot)

A robot drives through a building it has a map of. Somebody picks it up and puts it down somewhere else. Its wheels
noticed nothing. It has to find out by itself that it was kidnapped, and where it is now.

![Two identical rooms: the filter keeps both in mind until the robot leaves the room](kidnapped-robot/docs/kidnapping.gif)

*The red circle is the robot, the blue dots are where it might be. It was put into one of two rooms that look the same.
The filter of this project (left) finds both at once and keeps both in mind. For 4 s it is too sure of the wrong one;
in the corridor it sees the difference and corrects itself.*

**Result:** kidnapped 100 times in 20 buildings it had never seen, it found itself 100 times, typically within 2 s. AMCL,
the localization that comes with Nav2, managed 37 on the same recordings.

- **A particle filter** in plain C++ that doubts itself and searches the whole map when what it sees stops fitting.
- **Buildings from a number**, with twin rooms that a lidar cannot tell apart from inside.
- **A fair comparison:** every localization gets the same recordings, judged by the robot's true position.

C++17, ROS 2 Jazzy, Gazebo Harmonic, SLAM Toolbox, Nav2.

**Contents:** [Results](#results) · [How it works](#how-it-works) · [Run](#run) · [Benchmark](#benchmark) ·
[Limits](#limits) · [Packages](#packages) · [Test](#test)

## Results

The final exam, buildings 2000 to 2019 with five kidnappings each:

| 100 kidnappings | Found itself | In twin rooms | Time, median (longest) | Error, median | Sure but wrong |
| --- | --- | --- | --- | --- | --- |
| **This project** | **100 of 100** | 25 of 25 | 2.1 s (12.0) | 3.9 cm | 0.2 s |
| AMCL as Nav2 ships it | 37 of 100 | 6 of 25 | 28.3 s (59.4) | 7.7 cm | 5.6 s |
| AMCL with recovery | 33 of 100 | 7 of 25 | 23.4 s (54.6) | 8.0 cm | 5.4 s |

The goal was written down before: at least 95 of 100, and no fewer than the best AMCL. The exam ran with commit
`f04db1f`; [exam.csv](kidnapped-robot/docs/exam.csv) lists every kidnapping.

A robot has **found itself** when its estimate stays within 0.5 m and 15 degrees of the truth for 5 s, starting no later
than 60 s after the kidnapping. **Sure but wrong** is how long, on average per kidnapping, a localization trusted an
estimate that was further off than that. AMCL counts as sure below a standard deviation of 0.5 m, this filter says it
itself.

**The worst case** was in building 2003. The robot was put into one of two twin rooms. The filter took 6 s to notice, then
was sure of the other twin for almost 6 s, and corrected itself on the way out. In the other 99 kidnappings it was never
sure of a wrong place for more than 0.8 s. AMCL was for more than 5 s in about a third of them.

**One building was recorded twice.** The first recording of building 2012 lacked the position of the lidar on the robot
for its first 9 s, so the replays of all three localizations were void. It was recorded again with the same code, map and
places. Without it the result is 95 of 95 against 35 and 31.

**Is AMCL treated fairly?** With the settings Nav2 ships, AMCL never throws in random particles, so it is not made to
recover (`recovery_alpha_slow` and `recovery_alpha_fast` are 0). It is therefore also run with the values its
documentation recommends, 0.001 and 0.1. A third version with that, 10000 particles and updates as frequent as those of
this filter did worse on the tuning buildings, because it settled on a wrong place sooner, and was left out of the exam:

| 40 kidnappings, tuning buildings 10 to 17 | Found itself | In twin rooms | Time, median (longest) | Sure but wrong |
| --- | --- | --- | --- | --- |
| **This project** | **40 of 40** | 11 of 11 | 2.0 s (9.5) | 0.1 s |
| AMCL as Nav2 ships it | 10 of 40 | 2 of 11 | 21.2 s (57.0) | 6.4 s |
| AMCL with recovery | 17 of 40 | 3 of 11 | 22.3 s (58.0) | 4.2 s |
| AMCL with recovery, more particles and updates | 7 of 40 | 0 of 11 | 22.6 s (59.2) | 43.6 s |

## How it works

3000 particles, each a guess of where the robot is, move with the odometry and are weighed by how well the lidar fits the
map from there. That much is the usual Monte Carlo localization. What is different:

- **Doubt.** Normally nearly all beams end at a wall of the map. If fewer than 75% do in four scans in a row, the filter
  admits that it is lost, whether it was kidnapped or wrong all along.
- **Search by looking, not by luck.** AMCL adds a few random particles and hopes that one lands in the right place.
  Here 200000 random poses are compared with the present scan at once, and the 40 best distinct places are refined.
- **Twin rooms.** The first version was sometimes sure of the wrong twin. By chance one room had received more guesses
  and then won every draw. Now a place counts by how well it fits, not by how many guesses hit it, and particles are only
  drawn anew when most of the weight is on few of them.
- **Little trust in a beam.** Maps of twin rooms differ by a few centimetres of noise. Counted scan after scan, that
  noise looked like evidence. With a quarter of the trust in each beam the filter is fooled less often, though not never.

## Run

Needs Ubuntu 24.04 with ROS 2 Jazzy; [setup_ubuntu.sh](scripts/setup_ubuntu.sh) installs it. It also runs in WSL 2 on
Windows.

```bash
mkdir -p ~/ros2_ws/src && cd ~/ros2_ws
git clone -b kidnapped-robot https://github.com/mateusz13b/mobile-robotics.git src/mobile-robotics
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -y
colcon build --symlink-install && source install/setup.bash
ros2 launch kidnap_sim demo.launch.py
```

The robot wanders through building 3. Kidnap it from a second terminal, as often as you like:

```bash
source install/setup.bash
ros2 run kidnap_sim kidnap
```

`seed:=7` takes another building (then also `kidnap --seed 7`), `headless:=true` leaves out the windows.

## Benchmark

```bash
ros2 run kidnap_sim series --seeds 10-17 --out results/tuning
```

For every building this makes

1. **a map:** somebody who knows the way steers the robot through all rooms while SLAM Toolbox maps them from lidar and
   odometry. The walls are typically within 1 to 5 cm of the real ones;
2. **a recording:** the robot starts at a known place, wanders by lidar alone and is kidnapped every 70 s to a random
   place. It drives with the autopilot and the safety gate of
   [Blackout Racer](https://github.com/mateusz13b/mobile-robotics/tree/blackout-racer), so where it goes does not depend
   on any localization;
3. **a verdict** for every localization on this recording, played at four times real time.

`results.md` and `results.csv` have the outcome. A replay in which a localization missed the start of the recording is
void and repeated: in the first comparison AMCL lost up to 11 s that way and looked worse than it is.

**Buildings.** Two corridors, three rows of rooms with doors and furniture, and a passage; 14 to 20 m wide. In 60% of the rows
two rooms are twins: same size, door and furniture. The same number always gives the same building. Numbers 0 to 999 are
for tuning; 2000 to 2019 were the exam and are refused without `--exam`.

## Limits

- The building must look like its map. People and moved furniture are not simulated.
- The odometry of the simulation is better than that of a real robot, the lidar sees all around and 10 m far.
- The lidar must be in the centre of the robot.
- In a twin room there is no right answer. The robot has to leave it before it can know, and sometimes it is sure of
  the wrong twin for a few seconds until then, as in the film above.

## Packages

| Package | Contents |
| --- | --- |
| `kidnapped-robot/kidnap_core` | The particle filter in plain C++ without ROS, unit tested |
| `kidnapped-robot/kidnap_nodes` | The ROS 2 node around it: `scan`, `map` and odometry in, `map` → `odom`, `sure` and `particles` out |
| `kidnapped-robot/kidnap_sim` | Buildings, survey, recording, judge, series and launch files |
| `common/` | The robot and its simulation, shared by all projects |
| `blackout-racer/` | The [project before](https://github.com/mateusz13b/mobile-robotics/tree/blackout-racer), whose autopilot drives the robot here |

## Test

```bash
colcon test --executor sequential && colcon test-result --verbose
```

One package after another, because two simulations at once would hear each other. GitHub runs the same tests at every
push, one of them a kidnapping in Gazebo from which the robot must recover.
