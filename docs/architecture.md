# Architecture

The design separates reusable Python algorithms from ROS communication and visualization. A route planner can be tested using arrays and poses, without a running ROS graph.

## Package boundaries

| Package | Responsibility |
| --- | --- |
| `cleaner_app` | Pure Python domain modules and ROS node adapters |
| `cleaner_interfaces` | Typed action and message definitions shared by clients and nodes |
| `cleaner_description` | URDF, link/joint geometry and model assets |
| `cleaner_bringup` | Launch composition, parameters, map assets and RViz configuration |

Within `cleaner_app`, domain code is grouped by responsibility:

- `world.grid` and `world.generation`: coordinate conversion, map generation and traversability.
- `robot.kinematics`: simulated robot motion and state.
- `planning.astar`: grid path planning with robot clearance.
- `control.follower`: path following and goal completion.
- `control.mux`: arbitration between command sources.

ROS adapters are the `world_node`, `robot_node`, `navigation_node`, `command_mux` and `teleop` entry points. They convert messages to domain values and publish results; algorithms do not import ROS modules.

## Runtime data flow

```mermaid
flowchart LR
    RViz[RViz 2D Goal Pose] -->|/goal_pose| Navigation[Navigation node]
    Client[Action client] -->|/navigate_to_pose| Navigation
    World[World node] -->|/map| Navigation
    World -->|/map| Robot[Robot simulator]
    Navigation -->|Autonomous velocity| Mux[Command mux]
    Teleop[Keyboard control] -->|Manual velocity| Mux
    Mux -->|/cmd_vel| Robot
    Robot -->|Pose / odometry| Navigation
    Robot -->|TF and joint states| Visualization[RViz robot model]
    Description[URDF / robot_state_publisher] --> Visualization
    World -->|Map and world markers| Visualization
```

`/cmd_vel` has one command owner: the mux. Manual and autonomous sources do not publish competing commands directly to the simulator.

| Interface | Type | Purpose |
| --- | --- | --- |
| `/manual/cmd_vel` | `geometry_msgs/msg/Twist` | Keyboard/manual command source |
| `/autonomy/cmd_vel` | `geometry_msgs/msg/Twist` | Navigation command source |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | The mux's selected, bounded command |
| `/control/set_mode` | `cleaner_interfaces/srv/SetMode` | Select `auto`, `manual` or `stop` |
| `/control/stop` | `std_srvs/srv/Trigger` | Latch STOP mode |
| `/control/mode` | `std_msgs/msg/String` | Current command mode |
| `/robot_status` | `cleaner_interfaces/msg/RobotStatus` | Robot and placeholder container state |
| `/navigation/status` | `std_msgs/msg/String` | Navigation state |
| `/planned_path` | `nav_msgs/msg/Path` | Planned path for visualization |

Selecting a mode invalidates old commands. A stale velocity times out after the configured command timeout (`0.3 s` by default). Returning to auto mode requires a new navigation goal.

## Units and conventions

- Distances and map resolution are in metres; velocities are in metres per second.
- Angles are in radians; angular velocity is in radians per second.
- Robot radius defaults to `0.25 m`, with an extra `0.05 m` planning margin.
- Map/image indexing is converted at one boundary instead of scattered image flips.
- `map`, robot body frames and sensor/model frames have explicit TF relationships.

The model, collision footprint and planner use the same robot dimensions. The simulator remains a kinematic model; physical wheel dynamics and Gazebo are outside stages 1–3.

## Navigation contract

The same navigation engine accepts an RViz pose through `/goal_pose` or an action goal through `/navigate_to_pose`.

```mermaid
stateDiagram-v2
    [*] --> Idle
    Idle --> Planning: Valid goal
    Planning --> Following: Path found
    Planning --> Failed: Invalid or unreachable goal
    Following --> Succeeded: Goal tolerance reached
    Following --> Failed: Progress or motion failure
    Planning --> Cancelled: Cancel request
    Following --> Cancelled: Cancel request
    Succeeded --> Idle
    Failed --> Idle
    Cancelled --> Idle
```

Completion, cancellation and failure stop the autonomous velocity output. Manual/autonomous mode changes must not leave a stale movement command active. A replacement goal must have a defined ownership policy rather than silently running two controllers.

## World generation

The generator takes a seed and geometric constraints. It checks full obstacle footprints against walls, previously accepted obstacles and protected areas. Traversability is evaluated after accounting for the robot radius and safety margin.

A bounded number of attempts prevents an impossible placement request from hanging. A clear result reports whether the requested world can be produced; generation must not silently claim connectivity that was not checked.

## Cleaning mission (stage 4 under review)

Stage 4 adds mission state above goal navigation: choose a reachable rubbish target, navigate, validate pickup, update container contents, return to a reachable unloading pose, unload and resume. World state is authoritative for rubbish removal and container accounting. These mission transitions are not implemented as hidden side effects of the route planner.

```mermaid
flowchart LR
    Commands[Explicit start / pause / resume / stop] --> Mission[Mission node]
    Mission -->|NavigateToPose action| Navigation[Navigation node]
    Mission -->|CollectWaste / Unload operations| World[Authoritative world]
    World -->|/world/inventory| Mission
    Control[Command mux] -->|Control mode| Mission
    Mission -->|/mission/status| Observers[RViz / monitoring / tests]
```

The mission owns target selection and orchestration. The world owns rubbish identities, container contents and unloading history. `cleaner_interfaces/msg/Inventory` exposes `revision`, `load`, `capacity`, `collected_total`, `unloaded_total`, `remaining`, `unload_count`, `carried_ids` and `unload_history`.

Collection and unloading services use an `operation_id` for retry identity and return the resulting inventory. Retrying an applied operation must not collect the same item twice or unload a later batch. The full-mission review checks these world transactions independently from route planning.

`cleaner_interfaces/msg/MissionStatus` reports mission state, message, target rubbish ID, collection counts, load/capacity, skipped count and whether the mission is running. A completed navigation action is one input to the mission; it is not itself a successful pickup or unload.

The normal demo starts the mission idle. `cleaning.launch.py` opts into autostart, and manual/STOP interruption requires an explicit mission resume. See [mission commands](mission.md).