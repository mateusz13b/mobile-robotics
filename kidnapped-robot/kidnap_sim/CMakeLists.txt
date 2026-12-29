cmake_minimum_required(VERSION 3.22)
project(kidnap_sim)
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
ament_python_install_package(${PROJECT_NAME})
install(DIRECTORY launch worlds DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/make_building scripts/record scripts/replay
  scripts/survey DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_building test/test_building.py)
  ament_add_pytest_test(test_judge test/test_judge.py)
  ament_add_pytest_test(test_route test/test_route.py)
  find_package(launch_testing_ament_cmake REQUIRED)
  add_launch_test(test/test_kidnapping.py TIMEOUT 90 LABELS simulation)
endif()

ament_package()
