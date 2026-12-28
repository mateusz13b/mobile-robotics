cmake_minimum_required(VERSION 3.22)
project(racer_sim)
find_package(ament_cmake REQUIRED)
install(DIRECTORY config launch rviz worlds DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(launch_testing_ament_cmake REQUIRED)
  add_launch_test(test/test_drive.py TIMEOUT 90)
endif()

ament_package()
