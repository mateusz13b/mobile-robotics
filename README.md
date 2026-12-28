# Blackout Racer

[![ROS 2 Jazzy](https://github.com/mateusz13b/mobile-robotics/actions/workflows/jazzy.yml/badge.svg?branch=blackout-racer)](https://github.com/mateusz13b/mobile-robotics/actions/workflows/jazzy.yml?query=branch%3Ablackout-racer)

The lights went out on a race track the robot has never seen. No map, no camera, only a lidar and wheel
odometry: drive as fast as possible and touch nothing.

![The robot races past pillars at 3 m/s; beside it, what its lidar sees](blackout-racer/docs/race.gif)

**Result:** 20 of 20 unseen tracks, three laps each, at 3.0 m/s and without a touch. One touch of an earlier version is [still unexplained](#what-is-still-open).

- **An autopilot** compares whole ways through the gaps, 20 times a second, and takes the one that leads furthest.
- **A safety gate** has the last word before the motors. It lets a command through only if the robot can still stop
  after it, whoever drives: 104 attempts to crash the robot in the test, none succeeded.
- **A benchmark** races on any number of generated tracks and judges by the robot's true position.

C++17, ROS 2 Jazzy, Gazebo Harmonic. The algorithms have no ROS in them and are unit tested.

```mermaid
flowchart LR
  lidar[Lidar 20 Hz] --> gap[gap_follower]
  odom[Wheel odometry] --> gap
  gap -- wanted speed and turn --> gate[safety_gate 50 Hz]
  keys[Keyboard] -. or .-> gate
  lidar --> gate
  odom --> gate
  gate -- safe speed and turn --> motors[Motors]
```

**Contents:** [What it can do](#what-it-can-do) · [Run](#run) · [Results](#results) · [Autopilots](#autopilots) ·
[Safety gate](#safety-gate) · [How a track is made](#how-a-track-is-made) · [Benchmark](#benchmark) ·
[Nodes and topics](#nodes-and-topics) · [Test](#test)

## What it can do

| | |
| --- | --- |
| **Race by itself** | Finds its way through an unknown track with pillars at up to 3 m/s, without a map |
| **Get out of trouble** | Backs off, turns on the spot, squeezes through narrow gaps and remembers which way it came from |
| **Protect the robot** | Slows down or stops any driver, human or autopilot, before a crash, also in reverse and while turning |
| **Notice missing data** | Stops when the lidar, the odometry or the driver goes silent |
| **Be driven by hand** | From the keyboard, with the same protection |
| **Make tracks** | Any number of them, with or without pillars, the same again for the same seed |
| **Compare drivers** | Two autopilots on the same tracks, in parallel, with a table of results |
| **Explain failures** | Keeps the last 20 s of every run that went wrong |
| **Watch it** | Gazebo and RViz with one command, or without windows |

## Run

Needs Ubuntu 24.04 with ROS 2 Jazzy. On a fresh Ubuntu, [setup_ubuntu.sh](scripts/setup_ubuntu.sh) installs it:

```bash
curl -fsSLO https://raw.githubusercontent.com/mateusz13b/mobile-robotics/blackout-racer/scripts/setup_ubuntu.sh
bash setup_ubuntu.sh
```

On a Mac with Apple silicon it runs in a virtual machine: UTM (QEMU) with Ubuntu 24.04 for ARM, 6 cores and 16 GB of
memory. Choose the display card `virtio-gpu-pci`; with `virtio-gpu-gl-pci` Gazebo crashed.

In a new workspace:

```bash
mkdir -p ~/ros2_ws/src && cd ~/ros2_ws
git clone -b blackout-racer https://github.com/mateusz13b/mobile-robotics.git src/mobile-robotics
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -y
colcon build --symlink-install && source install/setup.bash
ros2 launch racer_sim race.launch.py seed:=7 driver:=gap
```

The last line is the race above. Without `driver:=gap` you drive, from a second terminal:

```bash
source install/setup.bash
ros2 run racer_nodes wasd_teleop
```

`W`/`S` change the speed and keep it, `A`/`D` steer while pressed, `Space` stops, `Q` quits.

| Argument | Meaning |
| --- | --- |
| `seed:=7` | random track number 7; without it a simple rectangle |
| `driver:=gap` | who drives: `gap`, `wall` or `keyboard` (default) |
| `pillars:=false` | the same track without pillars |
| `gate:=false` | without the safety gate |
| `headless:=true` | without windows |

## Results

**Final exam.** Twenty tracks that nobody had looked at or driven on, with pillars, three laps each. It was run
once, with the code of commit `317bb31`. The goal set in advance was 18 clean runs of 20.

| Clean | Touches | Speed, median (range) | Closest approach | Goal |
| --- | --- | --- | --- | --- |
| **20 of 20** | 0 | 3.00 m/s (2.80 to 3.22) | 8.6 cm | 18 of 20 |

All runs counted at the first attempt, and no pause of the safety gate was seen. Every run is in
[docs/exam.csv](blackout-racer/docs/exam.csv).

**Against a simple wall follower.** Three laps on each of 15 tuning tracks at up to 3 m/s, made with the
[benchmark](#benchmark):

| Driver | Track | Clean | Touches | Speed, median (range) | Closest approach |
| --- | --- | --- | --- | --- | --- |
| Follow the Gap | with pillars | 15 of 15 | 0 | 2.96 m/s (2.78 to 3.18) | 7.3 cm |
| Wall follower | with pillars | 0 of 15 | 0 | - | 5.5 cm |
| Follow the Gap | without pillars | 15 of 15 | 0 | 3.19 m/s (3.11 to 3.29) | 9.5 cm |
| Wall follower | without pillars | 15 of 15 | 0 | 2.37 m/s (2.09 to 2.60) | 30.4 cm |

Speed is measured along the centreline, so cutting a bend counts as faster than the robot really drives.

On 20 more tuning tracks with pillars (seeds 970 to 989), its first drive on them in Gazebo, Follow the Gap was
clean in 20 of 20, at 2.96 m/s.

### What went wrong before

The first series was clean on 13 of 15 tracks. On track 222 the robot turned around at a pillar, on track 888 it
went back and forth for good in a gap of 57 cm. The recorded scans showed why, and the second arc, the room that
depends on the speed and the way out of dead ends below are what came out of it.

### What is still open

- Track 888 remains the hardest: in 16 further runs of almost a minute the robot stood still for 5 s or more once.
- An earlier single lap on track 924 without pillars ended in a touch a few seconds after the start. A pause of the
  gate would explain it, but that run did not record any, and it has not happened again in more than 300 runs. The
  benchmark now measures such pauses: in one of 50 runs the motors got no command for 0.16 s.

## Autopilots

**Follow the Gap** (`driver:=gap`), a relative of the well-known method of that name: it compares whole ways
and not just directions. For every scan the robot looks at a fan of ways, each an arc followed by a
straight line or a second arc, and widens every lidar point by its own size to see how far it would fit
through. It takes the way that leads furthest and drives as fast as it can while still able to stop within it.

- **Why arcs and not just the deepest direction?** The first version picked a direction and steered towards it.
  The arc it then drove was not the line it had checked, and it got stuck at a pillar on 8 of 24 tracks.
- **Why a second arc?** With only a straight line after the first arc, a gap that ends right behind a pillar
  looked as good as one that leads on.
- **How close is too close?** At speed the robot leaves 11 cm on each side, so a gap it could only just pass
  looks closed and it takes the wider one. When it hardly moves, 6 cm are enough to squeeze out.
- **Why remember where it came from?** To a lidar the track looks the same both ways. After swerving around a
  pillar the robot sometimes found the way back more inviting. An imaginary wall now follows 1.5 m behind it.
- **Dead ends.** A standing robot may also turn on the spot or back off, and does not start again for less than a
  metre of free way. If the safety gate keeps refusing what it asks for, it moves a little straight back or forward.

**Wall follower** (`driver:=wall`), the simple driver to beat. Two lidar beams, one square to the robot and one
45 degrees ahead, give the distance to the right wall and the angle to it. The robot steers along the arc that
puts it 0.7 m from the wall a little further on, and slows down in tight bends.

## Safety gate

`cmd_vel_request` (keyboard or autopilot) → `safety_gate` → `cmd_vel` (motors)

Fifty times a second the gate plays the motion forward: the previous command until the new one takes
effect, then the new command for a moment, then full braking. If the robot's outline would come closer than
5 cm to any lidar point on the way, the command is slowed down along the same curve until it fits.

- **Why not a simple "stop if something is near" zone?** It either stops too late at 3 m/s or blocks slow
  driving close to walls. It also misses a corner of the robot swinging into a wall during a turn.
- **Why full braking in every check?** The way to stop was already proven safe one step earlier, so there is
  a way out as long as the assumptions under "Limits" hold.
- **No data, no driving.** The robot stops when the lidar, the odometry or the driver goes silent, and when a
  number is missing. Odometry that is a little old is moved on by its age.

Measured in Gazebo by the robot's true pose and the known walls, not by the lidar:

| Runs | Gate | Crashes | Closest approach |
| --- | --- | --- | --- |
| 34 at a wall at 3 m/s, some in reverse | on | 0 | 5.4 cm |
| 22 at a pillar at 3 m/s, some in reverse | on | 0 | 6.1 cm |
| 48 with random start, speed and turn | on | 0 | 6.0 cm |
| 10 of all kinds | off | 9 | contact |

**What 3 m/s uncovered.** With a driver who changes the command wildly, the unit test came within 1 cm of a
wall instead of 5. The gate assumed that the robot keeps its speed until a new command takes effect, but it is
still speeding up on the previous one. Now the gate counts on that command too. It also plays every motion for
the shortest and the longest latency (0.02 and 0.06 s; the way from a command to the wheels takes 11 to 39 ms in
Gazebo), because in a fast bend they end in different places. Twelve wild drivers with different latencies all
stay more than 3 cm away.

**Limits**

- Obstacles are assumed to stand still between two scans, and only what crosses the lidar's plane, 21 cm above the
  floor, is seen.
- The gate must run on time. While it does not, the last command stays in force: at 3 m/s straight at a wall, a
  pause of 0.12 s at the worst moment is enough for a touch. The gate can only report a pause, not make up for it.
- The robot brakes a little harder than the gate counts on, so in a bend it does not stop exactly where the gate
  expected. The 5 cm cover that; with a wild driver 3 to 4 cm of them are left.

## How a track is made

Every track is generated from a number, the seed. The same seed gives the same files byte for byte, so a result can
be repeated by anyone, and there are as many tracks as whole numbers.

![A track in four steps: random points, a rejected curve, the accepted curve, the finished track](blackout-racer/docs/track_steps.png)

1. **Points.** 8 to 14 points are placed around a circle, each at a random angle within its share of the circle and at
   35 to 100% of the radius. About half of the tracks are driven clockwise.
2. **Curve.** A closed cubic B-spline smooths the points into the centreline, which is scaled to a random length of 30
   to 60 m. It gets a point every 5 cm, each with its heading and curvature.
3. **Checks.** A curve is thrown away and drawn anew if
   - a bend is tighter than half the corridor's width and 0.3 m, so that the inner wall never folds;
   - it does not have at least two real bends in the direction of the lap and one against it, 30 degrees or more each;
   - two parts of the corridor come closer than 0.3 m to each other, wall to wall.

   This is strict: on average 25 curves are thrown away for one track (seeds 0 to 299). It still takes only about
   0.05 s.
4. **Walls.** The corridor is 1.6 to 2.2 m wide. Straight boxes follow each edge to within 1.5 cm, with as few pieces
   as possible, about 90 for a track. They overlap at the corners, so neither the robot nor a laser beam gets through.
5. **Start.** The robot starts in the middle of the straightest 3 m.
6. **Pillars.** One every 4 to 7 m, 20 to 30 cm thick and up to 35 cm off the centreline. On its wider side there
   is always a passage of about 0.75 m or more; the robot is 0.38 m wide. The narrower side may be a trap. Without pillars
   (`pillars:=false`) the walls stay the same, so both kinds can be compared.
7. **Files.** A world for Gazebo with glowing edges, and a JSON file with the centreline, the width and the pillars.

The tests check these rules on the written files of 100 tracks, not with the generator's own code: the width, the bends,
the distance between parts of the corridor, the passage at every pillar, and that a wall is seen in every direction.

![Twelve generated tracks](blackout-racer/docs/tracks.png)

To get the files of a track: `ros2 run racer_sim make_track --seed 7`.

Seeds 0 to 999 are for tuning. Seeds 1000 to 1019 were the final exam and stayed unseen until then, so
its result does not come from tracks the driver was tuned on.

## Benchmark

```bash
ros2 run racer_bench bench --seeds 0-14 --drivers gap wall --laps 3 --jobs 4 --out results/tuning
```

Every run gets a headless simulation of its own, `--jobs` of them at once. `--no-pillars` leaves the pillars out.
The exam seeds are refused unless `--exam` is given. Run one series at a time: two would share ROS domains.

The directory then holds `results.md` with a summary per driver and a table per track, `results.csv` with all
the numbers, and for every run that was not clean its last 20 s, such as `seed_7_wall.csv`. After a touch that is the
20 s before it and up to 2 s after it.

- A run ends as clean, touch, stuck, turned back, too slow or no result.
- No result means that the simulation failed, not the robot. Such a run is repeated once and the table says so.
- The log of a run is kept if it gave no result or if the safety gate reported a pause.
- `pose_gap_s` and `command_gap_s` are the longest times without a pose for the judge and without a command to the
  motors. If the judge was blind for more than 0.1 s, a run without a touch counts as no result.
- Speed is measured along the centreline in simulation time, so a slow computer does not change it.

## Nodes and topics

| Node | Listens to | Sends | Parameters |
| --- | --- | --- | --- |
| `gap_follower` | `scan`, `odom` | `cmd_vel_request` | `max_speed`, `radius`, `lateral_accel`, `brake` |
| `wall_follower` | `scan` | `cmd_vel_request` | `max_speed`, `left_wall`, `distance`, `lookahead`, `lateral_accel` |
| `wasd_teleop` | keys | `cmd_vel_request` | `max_speed`, `turn_rate` |
| `safety_gate` | `cmd_vel_request`, `scan`, `odom`, `tf` | `cmd_vel` | `margin`, `brake`, `latency`, `scan_timeout`, `odom_timeout`, `request_timeout` |

The simulation also sends `ground_truth`, the robot's true position. Only the judge and the tests listen to it.

**The robot** has two driven wheels and turns on the spot. It is 40 cm long and 38 cm wide, reaches 3 m/s, and speeds up
and brakes at up to 3 m/s². Its lidar looks all around with 960 beams, 20 times a second, up to 10 m, with 1 cm of noise.

## Packages

The racer is in `blackout-racer/`, the robot in `common/`, the installer in `scripts/`.

| Package | Contents |
| --- | --- |
| `racer_core` | Algorithms in plain C++ without ROS, unit tested |
| `racer_nodes` | ROS 2 nodes around them |
| `racer_sim` | Tracks and their generator, launch files, the driving test and the crash test |
| `racer_bench` | Series of races without windows and their table of results |
| [`rover_description`](common/rover_description) | The robot, shared with the projects to come |

## Test

```bash
colcon test && colcon test-result --verbose
```

GitHub runs the same tests at every push, those in Gazebo as a job of their own.

Three laps on another track, a longer crash test, and crash runs without the gate, which are meant to fail
(from the repository root):

```bash
SEED=3 LAPS=3 launch_test blackout-racer/racer_sim/test/test_laps.py
RUNS=13 SEED=51 launch_test blackout-racer/racer_sim/test/test_no_crash.py
RUNS=10 SEED=51 GATE=false launch_test blackout-racer/racer_sim/test/test_no_crash.py
```
