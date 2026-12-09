cmake_minimum_required(VERSION 3.16)
project(slam_car_ros LANGUAGES CXX)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(visualization_msgs REQUIRED)

# 直接使用原工程的算法源码，Windows 演示和 ROS 2 共用同一份实现。
get_filename_component(core_dir "${CMAKE_CURRENT_SOURCE_DIR}/../.." ABSOLUTE)
add_library(slamcar_core STATIC
  "${core_dir}/src/grid.cpp"
  "${core_dir}/src/navigation.cpp"
)
target_compile_features(slamcar_core PUBLIC cxx_std_17)
target_include_directories(slamcar_core PUBLIC "${core_dir}/include")

add_library(slamcar_simulation STATIC "${core_dir}/src/simulation.cpp")
target_link_libraries(slamcar_simulation PUBLIC slamcar_core)

add_executable(search_sim src/search_sim.cpp)
target_link_libraries(search_sim slamcar_simulation)
ament_target_dependencies(search_sim
  rclcpp geometry_msgs nav_msgs std_msgs visualization_msgs
)

add_executable(search_live src/search_live.cpp)
target_link_libraries(search_live slamcar_core)
ament_target_dependencies(search_live rclcpp geometry_msgs nav_msgs sensor_msgs std_msgs tf2)

add_executable(mock_dmvio src/mock_dmvio.cpp)
target_link_libraries(mock_dmvio slamcar_simulation)
ament_target_dependencies(mock_dmvio rclcpp geometry_msgs nav_msgs sensor_msgs std_msgs)

install(TARGETS search_sim search_live mock_dmvio DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})
ament_package()
