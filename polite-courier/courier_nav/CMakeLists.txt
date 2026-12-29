cmake_minimum_required(VERSION 3.22)
project(courier_nav)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE RelWithDebInfo)
endif()
add_compile_options(-Wall -Wextra)

find_package(ament_cmake REQUIRED)
set(dependencies
  courier_msgs geometry_msgs message_filters nav2_core nav2_costmap_2d nav_msgs pluginlib rclcpp
  rclcpp_lifecycle sensor_msgs std_msgs tf2 tf2_geometry_msgs tf2_ros visualization_msgs)
foreach(dependency courier_core ${dependencies})
  find_package(${dependency} REQUIRED)
endforeach()

add_library(courier_plugins SHARED src/cautious_controller.cpp src/keep_right_layer.cpp
  src/people_layer.cpp)
target_link_libraries(courier_plugins courier_core::courier_core)
ament_target_dependencies(courier_plugins ${dependencies})
pluginlib_export_plugin_description_file(nav2_core controller.xml)
pluginlib_export_plugin_description_file(nav2_costmap_2d layer.xml)

add_executable(people_tracker src/people_tracker.cpp)
target_link_libraries(people_tracker courier_core::courier_core)
ament_target_dependencies(people_tracker ${dependencies})

install(TARGETS courier_plugins LIBRARY DESTINATION lib)
install(TARGETS people_tracker DESTINATION lib/${PROJECT_NAME})

ament_package()
