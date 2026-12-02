cmake_minimum_required(VERSION 3.8)
project(finder_imu)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(Threads REQUIRED)

add_executable(imu_node src/imu_node.cpp)
target_compile_features(imu_node PRIVATE cxx_std_17)
target_compile_options(imu_node PRIVATE -Wall -Wextra -Wpedantic)
ament_target_dependencies(imu_node rclcpp rcl_interfaces sensor_msgs)
target_link_libraries(imu_node Threads::Threads)

install(TARGETS imu_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})
install(FILES README.md DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(imu_pty test/test_imu_pty.py
    ENV "FINDER_IMU_NODE=$<TARGET_FILE:imu_node>"
    TIMEOUT 45)
endif()

ament_package()
