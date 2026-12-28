# Independent review and acceptance checks — stages 1–3

Scope: Python simulation, map/waste generation, URDF/TF, point-to-point navigation,
manual/auto source selection and safe stopping. The collection/container mission
(stage 4) is intentionally not implemented or certified by these tests.

## Final acceptance

Environment: Ubuntu 22.04 under WSL2, ROS 2 Humble, Python 3.10.

- Full domain suite (`tests` plus `src/cleaner_app/test`): **51 passed, 1 deselected in 7.02 s**. The ROS case is deselected by its marker.
- ROS integration: **1 passed, 46 deselected in 16.24 s** against the rebuilt installed workspace.
- The ROS fixture created its own `rviz:=false` launch in ROS domain 73 and stopped
  its complete process group afterward. It did not control the interactive demo.

## Coverage

- Bottom-up occupancy coordinates, cell centres, metric origins and out-of-map rejection.
- Circular footprint clearance at obstacles and world boundaries.
- A* invalid/unreachable goals, expansion budget, diagonal corner-cut rejection,
  continuous segment clearance and actual start/goal preservation.
- Bounded follower commands, shortest angular turn, cancellation and closed-loop
  planner/follower/simulator execution around an obstacle.
- Actual house map, seed 42, route `(2.5, 4.5)` to `(5.0, 5.0)`: reaches the goal
  within tolerance without stalling while using the navigation clearance radius.
- Deterministic map/waste generation, distinct waste IDs, geometric obstacle gaps,
  protected spawn regions, connected robot free space and bounded attempts.
- Command source selection, stale command timeout, cleared commands on mode changes,
  latched STOP and rejection/safe handling of non-finite commands.
- Motion substeps prevent crossing a wall or the map boundary during a long update.
- ROS action rejection of outside goals and invalid quaternions; valid action goal
  execution with feedback and success; `/goal_pose` execution; TF availability.
- Manual selection preempts navigation. STOP suppresses both command sources;
  returning to auto does not resume a stale command.
- Pausing the robot process belonging to the test launch causes the odometry
  watchdog to abort navigation and publish zero commands. The process is resumed
  in `finally` before launch teardown.

## Reproduction

From the repository root:

```bash
PYTHONPATH=src/cleaner_app python3 -m pytest -q tests src/cleaner_app/test -m 'not ros'
```

After building the complete workspace:

```bash
source /opt/ros/humble/setup.bash
source /opt/autonomous_cleaner_ws/install/setup.bash
RUN_ROS_TESTS=1 python3 -m pytest -q tests -m ros
```

Do not replace `PYTHONPATH` with only the source directory in the ROS invocation:
that would remove ROS Python bindings added by the setup scripts. The installed
workspace is a copied build; rebuild after source changes before acceptance tests.

## Review boundaries

These checks cover static maps and the current ideal circular robot simulation.
They do not certify physical hardware, moving obstacle avoidance, multi-robot
coordination, SLAM, or the later waste-collection mission. Additional tracking
clearance in the planner may reject a narrow route even when the smaller geometric
robot footprint could fit; rejection and a zero command are the safe outcome.

## Final metadata and CI review

All four package manifests and the three Python setup metadata files consistently
use `LicenseRef-Project-Notice`. `LICENSE-NOTICE.md` explains unresolved inherited
assignment/map provenance instead of asserting an unsupported open-source grant.
This supports honest local delivery; public redistribution still requires the
project owner's licensing/provenance decision. Maintainer contact placeholders
remain an editorial item before public release.

CI installs NumPy/OpenCV/pytest and ROS dependencies, builds all packages, runs
the full domain suite and an isolated opt-in ROS suite. The ROS invocation retains
the environment populated by the ROS/workspace setup scripts. A module-level
pytest skip was replaced by a marker and conditional ROS imports: this avoids
ROS pytest-plugin directory discovery skipping all domain tests when the full
ROS environment is sourced. No implementation files were changed by this review.
