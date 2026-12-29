# Autonomous cleaning mission

Stage 4 is under implementation and review. This document describes the mission contract; it does not claim that the full-mission acceptance checks have passed yet.

## Start a cleaning session

After building and sourcing the workspace:

```bash
ros2 launch cleaner_bringup cleaning.launch.py seed:=42
```

The cleaning launch starts the mission automatically. The normal navigation demo starts the mission node idle:

```bash
ros2 launch cleaner_bringup demo.launch.py seed:=42
bash scripts/mission.sh start
```

Use the helper from the repository root in another terminal. An equivalent explicit opt-in launch is `ros2 launch cleaner_bringup demo.launch.py autostart_mission:=true seed:=42`.

For the prepared Windows/WSL setup:

```powershell
powershell.exe -NoProfile -ExecutionPolicy Bypass -File .\scripts\start.ps1 autostart_mission:=true seed:=42
```

The execution policy option applies only to this PowerShell process. It does not change the system policy.

## Mission behaviour

The mission selects a reachable rubbish target and delegates movement to the existing navigation action. The world validates collection and unloading; arriving at a navigation goal does not by itself remove rubbish or change the container.

The default world has a finite set of **10 rubbish items** and a container capacity of **4**. Rubbish is not automatically replenished during this mission. The intended complete run unloads **4, 4 and 2** items, then stops with no rubbish remaining and an empty container. A final partial container is returned to the station too.

The mission must handle an unreachable target, failed navigation and changes of control ownership without repeatedly driving toward a failed target. It reports its state through `/mission/status`; authoritative world counts and unload history are published through `/world/inventory`.

## Pause, resume and stop

```bash
bash scripts/mission.sh pause
bash scripts/mission.sh resume
bash scripts/mission.sh stop
```

These commands call the matching `std_srvs/srv/Trigger` service: `/mission/start`, `/mission/pause`, `/mission/resume` or `/mission/stop`. The helper prints the service response; a service accepting a command is not evidence that the whole cleaning mission has finished.

Windows examples:

```powershell
powershell.exe -NoProfile -ExecutionPolicy Bypass -File .\scripts\mission.ps1 -Command start
powershell.exe -NoProfile -ExecutionPolicy Bypass -File .\scripts\mission.ps1 -Command pause
powershell.exe -NoProfile -ExecutionPolicy Bypass -File .\scripts\mission.ps1 -Command resume
powershell.exe -NoProfile -ExecutionPolicy Bypass -File .\scripts\mission.ps1 -Command stop
```

Pause and stop cancel mission-owned navigation and stop its motion. Switching to manual control or latching the control STOP mode interrupts the mission. Selecting auto mode alone does not resume a previously interrupted mission: issue the explicit mission resume command when ready.

Mission stop keeps the ROS demo running. To shut down the whole launch, use Ctrl+C in its terminal or `scripts/stop.ps1`.

## Observe progress

With ROS and workspace setup sourced:

```bash
ros2 topic echo --once /mission/status
ros2 topic echo --once /world/inventory
```

The inventory is the source of truth for remaining rubbish, container contents and unloading history. Use it together with mission state when checking completion. Do not infer completion from an empty planned path or from one `Goal reached` message.

## Acceptance evidence

The final review will record the finite 10-item run, the 4/4/2 unload history, the final empty container, pause/resume and manual interruption. Until that evidence is recorded, the historical verification report applies to stages 1–3 only.
