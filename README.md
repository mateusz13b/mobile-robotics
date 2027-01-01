# Mobile robotics

<p align="center">
  <img alt="C++17" src="https://img.shields.io/badge/C++-17-8aadf4?style=for-the-badge&labelColor=363a4f&logo=cplusplus&logoColor=white">
  <img alt="Python 3" src="https://img.shields.io/badge/Python-3-a6da95?style=for-the-badge&labelColor=363a4f&logo=python&logoColor=white">
  <img alt="ROS 2 Jazzy and Humble" src="https://img.shields.io/badge/ROS_2-Jazzy_|_Humble-b7bdf8?style=for-the-badge&labelColor=363a4f&logo=ros&logoColor=white">
  <img alt="PyTorch reinforcement learning" src="https://img.shields.io/badge/PyTorch-RL-f5a97f?style=for-the-badge&labelColor=363a4f&logo=pytorch&logoColor=white">
  <a href="LICENSE"><img alt="License" src="https://img.shields.io/github/license/mateusz13b/mobile-robotics?style=for-the-badge&labelColor=363a4f&color=c6a0f6"></a>
</p>

Autonomous mobile robots in simulation. Every project has a branch of its own.

| Project | What makes it different | Technologies |
| --- | --- | --- |
| [Blackout Racer](https://github.com/mateusz13b/mobile-robotics/tree/blackout-racer) | **Speed without a map.** It sees an unknown track for the first time, decides 20 times a second from one lidar scan and races at 3 m/s. A safety gate stops any driver, human or autopilot, before a crash. 20 of 20 unseen tracks without a touch. | C++17, ROS 2 Jazzy, Gazebo Harmonic, gap following, lidar |
| [Kidnapped Robot](https://github.com/mateusz13b/mobile-robotics/tree/kidnapped-robot) | **Knowing where it is.** Carried to another place, it notices by itself that its position is wrong and finds itself again, even among rooms that look the same. 100 of 100 kidnappings solved; AMCL, the standard of Nav2, solved 37. | C++17, ROS 2 Jazzy, Gazebo Harmonic, particle filter, SLAM Toolbox, Nav2 |
| [Autonomous Cleaner](https://github.com/mateusz13b/mobile-robotics/tree/cleanup-robot) | **A whole job from start to end.** It decides what to fetch next, plans the way, fills its container, unloads at the station and can be interrupted by hand at any moment. 20 of 20 furnished houses cleaned completely. | Python, ROS 2 Humble, RViz, A\*, path following, state machine, URDF |
| [Polite Courier](https://github.com/mateusz13b/mobile-robotics/tree/polite-courier) | **Living among people.** It delivers parcels in a hospital, sees people by lidar, keeps right, gives way and is careful at blind corners, through plugins of its own for Nav2. In 100 deliveries people had to stop 44 times; with the controllers of Nav2 76 and 91 times. | C++17, ROS 2 Jazzy, Nav2 plugins, Gazebo Harmonic, Kalman filter, lidar, animated people |
| [Sure-Footed](https://github.com/mateusz13b/mobile-robotics/tree/sure-footed) | **Legs that learn, and a planner that knows them.** A four-legged robot taught itself to walk over stairs, rubble and slippery ground, then learned from its own walks what each piece of ground costs in time, energy and risk, and plans its way by that. 98 of 100 unseen courses; the shortest way arrived 29 times. Compared with good hand-made rules it is 11 % faster for the same energy. | Python, PyTorch, reinforcement learning (PPO), MuJoCo Warp on the GPU, RRT\*, neural cost map, SciPy, URDF of the Unitree Go2 |
