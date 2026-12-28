cmake_minimum_required(VERSION 3.22)
project(racer_core)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE RelWithDebInfo)  # several times faster than no optimisation at all
endif()
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)

add_library(racer_core SHARED
  src/gap_follower.cpp
  src/keyboard_drive.cpp
  src/safety_gate.cpp
  src/scan.cpp
  src/standstill.cpp
  src/wall_follower.cpp
  src/way_back.cpp)
target_include_directories(racer_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)

install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(TARGETS racer_core EXPORT export_racer_core
  LIBRARY DESTINATION lib ARCHIVE DESTINATION lib RUNTIME DESTINATION bin)
ament_export_targets(export_racer_core HAS_LIBRARY_TARGET)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_gap_follower test/test_gap_follower.cpp)
  target_link_libraries(test_gap_follower racer_core)
  ament_add_gtest(test_keyboard_drive test/test_keyboard_drive.cpp)
  target_link_libraries(test_keyboard_drive racer_core)
  ament_add_gtest(test_safety_gate test/test_safety_gate.cpp)
  target_link_libraries(test_safety_gate racer_core)
  ament_add_gtest(test_wall_follower test/test_wall_follower.cpp)
  target_link_libraries(test_wall_follower racer_core)
endif()

ament_package()
