# Local acceptance snapshot

The stages 1–3 delivery was checked in Ubuntu 22.04 / ROS 2 Humble under WSL2.

- All four ROS packages built successfully in `/opt/autonomous_cleaner_ws`.
- The complete domain suite passed: 51 test cases across `tests` and `src/cleaner_app/test`.
- The isolated headless ROS acceptance test passed. It covers action navigation, goal input, command ownership, mode changes and stopping.
- An actual Windows PowerShell 5 invocation of `scripts/set-goal.ps1 -X 2.5 -Y 5.3 -Yaw 0.0` was accepted; the robot moved and reported `Goal reached`.
- RViz displayed the map, URDF model and route with Global Status OK.
- PowerShell helper path conversion and argument forwarding were checked, including paths containing spaces. Bash helpers passed syntax checks.

See [the reviewer report](../tests/REVIEW.md) for algorithm and ROS test details and [README](../README.md#tests) for reproduction commands. The GitHub Actions workflow is configured; this snapshot records local verification rather than a remote workflow run.

These results cover goal navigation and the simulated world. Autonomous rubbish selection, pickup, container management and return-to-station missions remain stage 4.