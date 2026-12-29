cmake_minimum_required(VERSION 3.22)
project(courier_core)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE RelWithDebInfo)  # several times faster than no optimisation at all
endif()
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)

add_library(courier_core SHARED src/caution.cpp src/floor_plan.cpp src/keep_right.cpp src/people_tracker.cpp src/personal_space.cpp)
target_include_directories(courier_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)

install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(TARGETS courier_core EXPORT export_courier_core
  LIBRARY DESTINATION lib ARCHIVE DESTINATION lib RUNTIME DESTINATION bin)
ament_export_targets(export_courier_core HAS_LIBRARY_TARGET)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  foreach(name caution keep_right people_tracker personal_space)
    ament_add_gtest(test_${name} test/test_${name}.cpp)
    target_link_libraries(test_${name} courier_core)
  endforeach()
endif()

ament_package()
