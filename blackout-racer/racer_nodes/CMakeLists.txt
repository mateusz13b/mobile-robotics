cmake_minimum_required(VERSION 3.22)
project(racer_nodes)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE RelWithDebInfo)  # several times faster than no optimisation at all
endif()
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(racer_core REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)

add_executable(wasd_teleop src/wasd_teleop.cpp)
target_link_libraries(wasd_teleop
  racer_core::racer_core rclcpp::rclcpp ${geometry_msgs_TARGETS})

add_executable(safety_gate src/safety_gate.cpp)
target_link_libraries(safety_gate
  racer_core::racer_core rclcpp::rclcpp tf2::tf2 tf2_ros::tf2_ros
  tf2_geometry_msgs::tf2_geometry_msgs
  ${geometry_msgs_TARGETS} ${nav_msgs_TARGETS} ${sensor_msgs_TARGETS})

add_executable(wall_follower src/wall_follower.cpp)
target_link_libraries(wall_follower
  racer_core::racer_core rclcpp::rclcpp ${geometry_msgs_TARGETS} ${sensor_msgs_TARGETS})

add_executable(gap_follower src/gap_follower.cpp)
target_link_libraries(gap_follower
  racer_core::racer_core rclcpp::rclcpp tf2::tf2 tf2_geometry_msgs::tf2_geometry_msgs
  ${geometry_msgs_TARGETS} ${nav_msgs_TARGETS} ${sensor_msgs_TARGETS})

install(TARGETS gap_follower safety_gate wall_follower wasd_teleop DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(launch_testing_ament_cmake REQUIRED)
  add_launch_test(test/test_safety_gate_node.py TIMEOUT 60)
endif()

ament_package()
