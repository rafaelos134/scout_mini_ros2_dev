cmake_minimum_required(VERSION 3.8)
project(livox_to_pointcloud2)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(livox_ros_driver2 REQUIRED)

add_executable(livox_to_pointcloud2_node src/livox_to_pointcloud2_node.cpp)
target_compile_features(livox_to_pointcloud2_node PUBLIC cxx_std_17)
ament_target_dependencies(livox_to_pointcloud2_node rclcpp sensor_msgs livox_ros_driver2)

install(TARGETS livox_to_pointcloud2_node DESTINATION lib/${PROJECT_NAME})

ament_package()
