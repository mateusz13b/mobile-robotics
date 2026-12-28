cmake_minimum_required(VERSION 3.22)
project(racer_nodes)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(racer_core REQUIRED)
find_package(rclcpp REQUIRED)

add_executable(wasd_teleop src/wasd_teleop.cpp)
target_link_libraries(wasd_teleop
  racer_core::racer_core rclcpp::rclcpp ${geometry_msgs_TARGETS})
install(TARGETS wasd_teleop DESTINATION lib/${PROJECT_NAME})

ament_package()
