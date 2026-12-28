# Reproducible demo

This demo covers stages 1–3: generated world, URDF visualization and goal navigation.

1. Build the project in an external colcon workspace and source its `install/setup.bash`.
2. Launch `ros2 launch cleaner_bringup demo.launch.py seed:=42`.
3. Inspect the map, robot model and obstacle placement in RViz.
4. Select **2D Goal Pose**. Click a free, reachable position and drag to choose the target heading.
5. Observe the planned path, robot pose and navigation result.
   For an exact small target, run `bash scripts/set-goal.sh 2.5 5.3 0.0` from the repository root in another terminal. Keep the system in auto mode for this step.
6. Submit a target within an obstacle or outside the navigable map. The robot should report failure and remain stopped.
7. Cancel a helper goal with Ctrl+C, or launch `bash scripts/teleop.sh` in a separate terminal to select manual mode. Hold W/A/S/D to drive, use Space to stop, and X to latch STOP mode. U selects auto mode; send a new goal afterward. Verify that only the chosen command source controls motion.
8. End the launch using Ctrl+C.

For automated evidence, run the opt-in ROS integration tests after building. They use a headless launch and an isolated ROS domain.

A future cleaning demo will additionally show target selection, pickup, a full container, return to the station and unloading. Those behaviours belong to stage 4.
