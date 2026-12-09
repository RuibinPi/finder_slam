cmake_minimum_required(VERSION 3.15)
project(slam_car_step_scan LANGUAGES CXX)

add_library(step_scan_core STATIC
  core/src/grid.cpp
  core/src/navigation.cpp
  core/src/step_search.cpp
)
target_include_directories(step_scan_core PUBLIC core/include)
target_compile_features(step_scan_core PUBLIC cxx_std_17)

add_library(step_scan_simulation STATIC core/src/simulation.cpp)
target_link_libraries(step_scan_simulation PUBLIC step_scan_core)

include(CTest)
if(BUILD_TESTING)
  add_executable(step_scan_tests tests/step_scan_tests.cpp)
  target_link_libraries(step_scan_tests PRIVATE step_scan_simulation)
  add_test(NAME step_scan_cycle COMMAND step_scan_tests)
endif()

option(STEP_SCAN_CORE_ONLY "Build the core and its tests without ROS 2" OFF)
if(STEP_SCAN_CORE_ONLY)
  return()
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)

add_executable(search_step_scan src/search_step_scan.cpp)
target_link_libraries(search_step_scan step_scan_core)
ament_target_dependencies(search_step_scan rclcpp geometry_msgs nav_msgs sensor_msgs std_msgs tf2)

add_executable(mock_step_scan src/mock_step_scan.cpp)
target_link_libraries(mock_step_scan step_scan_simulation)
ament_target_dependencies(mock_step_scan rclcpp geometry_msgs nav_msgs sensor_msgs std_msgs)

install(TARGETS search_step_scan mock_step_scan DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})
ament_package()
