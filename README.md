# Mobile robotics

[![ROS 2 Jazzy](https://github.com/mateusz13b/mobile-robotics/actions/workflows/jazzy.yml/badge.svg?branch=blackout-racer)](https://github.com/mateusz13b/mobile-robotics/actions/workflows/jazzy.yml?query=branch%3Ablackout-racer)

Autonomous mobile robots in simulation: C++17, ROS 2 Jazzy, Gazebo Harmonic.

## [Blackout Racer](blackout-racer)

[![The robot races past pillars at 3 m/s; beside it, what its lidar sees](blackout-racer/docs/race.gif)](blackout-racer)

Race through a dark track the robot has never seen, with only a lidar and wheel odometry. Clean on 20 of 20 unseen
tracks at 3 m/s, with a safety gate that checks every command before it reaches the motors.

## Layout

| Folder | Contents |
| --- | --- |
| `blackout-racer/` | the project above |
| `common/` | what the projects share, such as the robot model |
