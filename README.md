# Sure-Footed

A four-legged robot that learns to walk over rubble and stairs, and then plans its way knowing
what its own legs can do: climb over, or go around.

![Three planners on one course](docs/planners.gif)

*One course, one walking policy, three planners. The shortest way gets stuck at a wall, the
hand-made rules make a long detour, the learned cost knows that the robot can cross the slippery
ridge. Four times as fast as life.*

## The exam

100 courses that nobody had seen, run once on commit `8fda9c1` with everything frozen. All planners
share the RRT*, the smoothing and the walking policy; only the cost of a metre differs.

| Planner | Arrived | Stuck | Fallen |
| --- | --- | --- | --- |
| Shortest way | 29 | 68 | 3 |
| Hand-made rules: length, steps, slopes, slippery places | 97 | 3 | 0 |
| **Learned cost** | **98** | 2 | 0 |

| Learned cost against hand-made rules, where both arrived | Energy | Time |
| --- | --- | --- |
| Each with its best settings (95 courses) | 0 % (95 %: -2 to +1) | **-11 %** (-14 to -9) |
| Both at 0.6 m/s, so that only the way differs (96 courses) | **-5 %** (-7 to -4) | **-7 %** (-9 to -6) |

What it says:

- Knowing the ground matters most: the shortest way arrives 29 times, both others almost always.
- The learned cost does **not** arrive more often than good hand-made rules; 98 against 97 is
  chance.
- Its ways are shorter, because it knows what the robot can climb: it is faster for the same energy,
  and at the same speed it needs a little less of both.

| Goal set before the measurements | Result |
| --- | --- |
| Level floor: 100 of 100 walks, speed off by up to 0.15 m/s | first policy 100 of 100; the frozen one 99, speed off by 0.05 m/s: **missed by one fall** |
| Medium ground: at least 90 % | 100 of 100 |
| Exam: at least 90 of 100 | 98 |
| Arrives more often than the shortest way | 98 against 29 |
| Not less often than hand-made rules, with 10 % less energy | 98 against 97, but the same energy: **missed** |
| Motors: torque within the limit, above 90 % of it less than 5 % of the time, joints too fast less than 0.1 % | 0.002 % and 0.001 % |

Every walk is in [`docs/exam`](docs/exam).

## Learning to walk

![Policies of different age](docs/learning.gif)

About an hour on one laptop GPU: first a level floor, then rough ground that gets harder as the
robot gets better.

| Check, new grounds | Result |
| --- | --- |
| Three metres over medium slopes, stairs and rubble | 100 of 100 |
| Ten seconds of random commands on a level floor | 399 of 400, the one fall while walking backwards |
| Speed on the level floor | off by 0.05 m/s on average |

## How it works

```
goal -> RRT* on the learned cost -> smoothing -> wanted speed -> walking policy -> 12 motors
              ^                                                                       |
     cost network  <------ training walks: time, energy, falls  <---------------------+
```

| Part | State |
| --- | --- |
| Robot from the official URDF of the Unitree Go2 | done |
| Grounds from a seed: rough, slopes, stairs, rubble, slippery places | done |
| Record of a walk, its numbers and pictures | done |
| Training environment for thousands of robots on the GPU | done |
| Walking policy on a level floor | done |
| Walking policy on rough ground | done |
| Cost network | done |
| RRT*, smoothing, three planners | done, settings frozen |
| Exam on 100 unseen courses | done |

## The robot and its limits

The URDF is the only source of the robot; `model.py` turns it into a MuJoCo model, and a test
compares mass, joints and limits. The motors keep the limits of the real robot:

| Joint | Torque up to | Speed up to |
| --- | --- | --- |
| Hip, thigh | 23.7 N·m | 30.1 rad/s |
| Calf | 45.43 N·m | 15.7 rad/s |

- The faster a motor turns, the less it can push; at its top speed it cannot push at all. The URDF
  gives only the two ends, so the straight line between them is an **assumption**.
- A hard landing can still turn a joint faster than its motor could. Such moments are counted.
- The URDF gives no limit of acceleration, so none is drawn.
- Rotor inertia and joint friction are not in the URDF; they come from the Go2 of
  [MuJoCo Menagerie](https://github.com/google-deepmind/mujoco_menagerie/tree/main/unitree_go2).
- The robot does not collide with itself.

## What the ground costs

The trained robot walked 606 000 stretches of half a metre over 72 training courses. From the
heights, the friction and the speed a small network learned what a stretch costs. On 90 500
stretches of 24 other courses it was compared with the best formula of step height, slope and speed,
fitted to the same walks:

| Prediction | Network | Formula |
| --- | --- | --- |
| Energy, share explained | 0.83 | 0.49 |
| Time, share explained | 0.94 | 0.92 |
| Risk: a failed stretch is ranked above a passed one | 98.0 % | 95.9 % |

## The planners on the 50 check courses

All use the same RRT*, smoothing and walking policy; only the cost of a metre differs. Every
setting was chosen here by one rule: the most arrivals, among equals the least energy. The exam
courses stayed closed until then.

| Planner | Arrived |
| --- | --- |
| Shortest way | 13 of 50 |
| Hand-made rules: length, steps, slopes, slippery places | 50 of 50 |
| Learned cost | 50 of 50 |

| Learned cost against hand-made rules | Energy | Time |
| --- | --- | --- |
| Each with its best settings | -2 % (95 %: -4 to 0) | -12 % (-16 to -9) |
| Both at 0.6 m/s, so that only the way differs | -7 % (-10 to -5) | -9 % (-12 to -7) |

![RRT* at work](docs/tree.gif)

- RRT* uses chance: ten seeds change the cost of a way by 1.2 % (standard deviation, learned cost,
  10 courses).
- The learned cost knows what the robot can climb, so its ways are shorter.
- At first the hand-made rules knew nothing of friction and reached 46 of 50. With a price for
  slippery ground they reach all 50, so they are a strong rival and not a straw man.

## What is measured

Separate pictures of torque, speed and acceleration for each of the 12 motors, of the force under
each foot, of torque against speed, of power and of the effective torque, which stands for heating.
![The robot and one leg](docs/motors.gif)

The course of the first film, walked with the learned cost; the ridge comes after 19 seconds:

| Torque | Speed |
| --- | --- |
| ![Torque](docs/torques.png) | ![Speed](docs/velocities.png) |

| Acceleration | Force under the feet |
| --- | --- |
| ![Acceleration](docs/accelerations.png) | ![Force](docs/foot_forces.png) |

![Torque against speed](docs/motor_range.png)

The energy is mechanical work only; losses in the windings are not known from the URDF.

## Try it

Python 3.12. The tests of the robot and the ground need no GPU.

```bash
pip install -e .[dev]
pytest
python -m sure_footed.report results/stand   # numbers and pictures of a standing robot
```

Training needs an NVIDIA card (developed on 8 GB, in WSL 2):

```bash
pip install -e .[train]
python -m sure_footed.train logs/flat --iterations 500
python -m sure_footed.train logs/rough --rough --start logs/flat/model_499.pt --iterations 1500
python -m sure_footed.collect models/walk.pt results/cost/0.npz
python -m sure_footed.train_cost models/cost.pt --train results/cost/0.npz --test other.npz
```

The trained networks are in `models`, so walking and planning need no GPU:

```bash
python -m sure_footed.trial results/check --first 4000 --count 50
python -m sure_footed.report results/course --course 4034
```

## Limits

- The heights and the friction of the ground come from the simulator, not from a camera.
- Everything happens in simulation; no real robot was used.

## Credits

Unitree Go2 description: Unitree Robotics, BSD 3-Clause, see `sure_footed/go2`. Physics:
[MuJoCo](https://github.com/google-deepmind/mujoco) and
[MuJoCo Warp](https://github.com/google-deepmind/mujoco_warp). Learning: PPO of
[rsl_rl](https://github.com/leggedrobotics/rsl_rl). The rewards follow common practice, among
others the Go1 of [MuJoCo Playground](https://github.com/google-deepmind/mujoco_playground).
