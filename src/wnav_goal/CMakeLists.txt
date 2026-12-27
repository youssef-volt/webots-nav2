cmake_minimum_required(VERSION 3.16)
project(wnav_goal)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2 REQUIRED)

add_executable(goal_client src/goal_client.cpp)
ament_target_dependencies(goal_client
  rclcpp
  rclcpp_action
  nav2_msgs
  nav_msgs
  geometry_msgs
  tf2_ros
  tf2)

install(TARGETS goal_client DESTINATION lib/${PROJECT_NAME})
ament_package()
