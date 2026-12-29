# Polite Courier

[![ROS 2 Jazzy](https://github.com/mateusz13b/mobile-robotics/actions/workflows/jazzy.yml/badge.svg?branch=polite-courier)](https://github.com/mateusz13b/mobile-robotics/actions/workflows/jazzy.yml?query=branch%3Apolite-courier)

A robot delivers parcels in a hospital full of people. Getting there is easy; getting there without making a nurse jump
aside is not. This project teaches Nav2 to see people, to give way and to be careful at blind corners.

![What the robot sees and the hospital from above, with standard Nav2 and with this project](polite-courier/docs/courier.gif)

*The same delivery twice, 1.6 times as fast as real time. Above, Nav2 drives with Regulated Pure Pursuit and comes out
of the room right in front of a nurse, who has to stop. Below, this project waits in the door until she has passed.
Orange on the map: the robot; green: people; red: somebody the robot made stop.
[In full quality](polite-courier/docs/courier.mp4).*

**Result:** in 20 hospitals it had never seen, people had to stop for the robot 44 times in 100 deliveries. With the two
controllers of Nav2 it was 76 and 91 times. A delivery takes 31 s, 6 s longer than with the faster of them.
The goal, twice as polite as the better one, was [not reached](#results).

- **Three plugins for Nav2**, switched on in a normal settings file: a layer for the space of people, a layer that keeps
  the robot on the right side of corridors, and a controller that is careful at corners and gives way.
- **People found by lidar.** The robot sees only legs; their true positions are known to the judge alone.
- **A hospital from a number**, with beds, patients and animated people who walk, step aside and stop.

C++17, ROS 2 Jazzy, Nav2, Gazebo Harmonic. The algorithms have no ROS in them and are unit tested.

**Contents:** [Results](#results) · [How it works](#how-it-works) · [Run](#run) · [Benchmark](#benchmark) ·
[Limits](#limits) · [Packages](#packages) · [Test](#test) · [Credits](#credits)

## Results

The final exam, hospitals 3000 to 3019 with five deliveries each, the same for every driver:

| 100 deliveries each | Arrived | Touched somebody | Moving closer than 0.5 m | Had to step aside | Had to stop | Time, median (longest) |
| --- | --- | --- | --- | --- | --- | --- |
| **This project** | 100 | 1 | **1.9 s** per delivery | **91** | **44** | 31 s (60) |
| Regulated Pure Pursuit of Nav2 | 100 | 1 | 2.3 s per delivery | 126 | 76 | **25 s** (44) |
| MPPI, the default of Nav2 | 100 | **0** | 4.1 s per delivery | 155 | 91 | 39 s (71) |

**The goal was written down before**, and compares with the better rival on each count:

| Goal | Result | |
| --- | --- | --- |
| Nobody is touched | 1 touch | missed |
| As many deliveries arrive | 100 of 100 | reached |
| Half the time close to people | 17% less | missed |
| Half as many people have to stop | 42% fewer | missed |
| At most 25% slower | 24% slower | reached |

**How sure is this?** People stop less often than with Regulated Pure Pursuit: drawing the 20 hospitals again and again
puts the difference between 20% and 62%. The time close to people may be chance; there the range includes no difference at
all. Against MPPI everything but the touches is clearly better. In eight hospitals used for a last check before the exam
there was no difference to Regulated Pure Pursuit, 26 stops against 25, so a few hospitals say little.

**The touch** was real. The robot squeezed past somebody who was standing and grazed them by 4 cm.

**What is left** are mostly people who walk behind the robot. At 0.7 m/s it is slower than they are, and where it is
careful they have to wait too. All numbers are in [exam.csv](polite-courier/docs/exam.csv), the exam ran once with commit
`852dbc3`.

## How it works

```mermaid
flowchart LR
  scan[Lidar] --> tracker[people_tracker]
  map[Map] --> tracker
  tracker -- people and their speed --> space[PeopleLayer]
  tracker -- people and their speed --> careful[CautiousController]
  tracker -- scan without people --> planner[Nav2 planner]
  right[KeepRightLayer] --> planner
  space --> planner
  planner -- plan --> right
  planner -- plan --> careful
  careful -- slower or wait --> motors[Motors]
```

- **Finding people.** What the lidar sees but the map does not have is grouped, two legs to one person, and followed by
  a Kalman filter. In one drive it saw 94% of the people at 3 to 5 m, with an error of 9 cm.
- **The space of people** is not round. The next four seconds of their way belong to them, so the robot leaves their
  lane in time and rather passes behind than in front.
- **Keeping right.** For the planner both sides of a corridor are the same, so it met people head-on. The layer looks at the
  last plan and makes the left side costly for the next one.
- **Blind corners.** The controller looks along the plan for places it cannot see from which somebody could step out, and
  drives so that it could still stop.
- **Giving way.** It waits beside the lane of somebody who comes, but never in it. A robot that politely stops in the way
  is the worst of all; the first version did just that.

The driving itself is done by Regulated Pure Pursuit, held back by the controller. The robot knows where it is from the
particle filter of [Kidnapped Robot](https://github.com/mateusz13b/mobile-robotics/tree/kidnapped-robot).

## Run

Needs Ubuntu 24.04 with ROS 2 Jazzy; [setup_ubuntu.sh](scripts/setup_ubuntu.sh) installs it. Gazebo downloads the people
and the furniture at the first start.

```bash
mkdir -p ~/ros2_ws/src && cd ~/ros2_ws
git clone -b polite-courier https://github.com/mateusz13b/mobile-robotics.git src/mobile-robotics
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -y
colcon build --symlink-install && source install/setup.bash
ros2 launch courier_sim demo.launch.py
```

RViz shows the map, the people the robot has found and what its camera sees. Send it somewhere with **2D Goal Pose**.
`driver:=rpp` or `driver:=mppi` lets Nav2 drive without the plugins, `seed:=7` takes another hospital.

**In WSL 2 on Windows** Gazebo draws on the processor unless told otherwise. With these two lines a small scene ran 7.0
instead of 1.6 times as fast as real time on an RTX 4060:

```bash
export GALLIUM_DRIVER=d3d12
export MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA
```

## Benchmark

```bash
ros2 run courier_sim series --seeds 0-9 --with mppi rpp own --out results/tuning
```

Every driver makes the same five deliveries in every hospital, among people with the same timetable. A judge that knows
all true positions counts what they had to put up with. People step aside by up to 45 cm without being asked. If that is
not enough they stop, and turn back after 6 s. Robot and people count as disks of 28 and 25 cm.

**Do not run it faster than real time.** Nav2 plans and updates its costmaps by the clock on the wall. At three times the
speed the robot thinks a third as often, which spoiled all comparisons until it was noticed.

`layer` and `caution` are the two halves of this project on their own. On eight hospitals it was tuned on, people stopped 31
times for Regulated Pure Pursuit, 28 times with the layers alone and 14 times with the controller as well.

Hospitals 0 to 999 are for tuning; 3000 to 3019 were the exam and are refused without `--exam`.

## Limits

- The robot starts at a known place and has an exact map. Furniture that was moved is not simulated.
- The people follow fixed routes at a steady speed and do not walk in groups. Real ones are less patient and less
  predictable.
- Somebody counts as a person only after walking 0.3 m. Until then they are an obstacle like any other.
- Being careful costs time, and time in the corridor means more people behind the robot.

## Packages

| Package | Contents |
| --- | --- |
| `polite-courier/courier_core` | Tracker, space of people, keeping right and caution in plain C++, unit tested |
| `polite-courier/courier_nav` | The Nav2 plugins and the tracker node around them |
| `polite-courier/courier_people` | A Gazebo system that lets animated people walk, step aside and stop |
| `polite-courier/courier_sim` | Hospitals, judge, trials, series, film, settings and launch files |
| `common/` | The robot and its simulation, shared by all projects |
| `kidnapped-robot/`, `blackout-racer/` | The projects before; the first one tells the robot where it is |

## Test

```bash
colcon test --executor sequential && colcon test-result --verbose
```

GitHub runs the same tests at every push, one of them a delivery in Gazebo with people around.

## Credits

People and furniture come from [Gazebo Fuel](https://app.gazebosim.org/fuel) and are downloaded, not part of this
repository. Made by Wan Yi Seow, Roselle Carmen and others, under
[CC BY 4.0](https://creativecommons.org/licenses/by/4.0/): MalePatientBed, ElderLadyPatient, BedsideTable2, IVStand,
BPCart, PatientWheelChair and ScrubsTrolley, uploaded by OpenRobotics; NurseFemaleWalk, DoctorFemaleWalk, OpScrubsWalk
and PatientWalkingCane, uploaded by Luca. Male visitor, uploaded by WANG, is CC0.
