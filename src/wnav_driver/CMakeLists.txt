cmake_minimum_required(VERSION 3.16)
project(wnav_driver)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(webots_ros2_driver REQUIRED)
find_package(pluginlib REQUIRED)

# The Webots controller library is what a plugin calls to move a motor and read a sensor. It is
# shipped with the simulator, not with ROS, so its location comes from WEBOTS_HOME.
if(NOT DEFINED ENV{WEBOTS_HOME})
  message(FATAL_ERROR "WEBOTS_HOME is not set: the Webots controller library is needed to build a plugin")
endif()
set(WEBOTS_INCLUDE "$ENV{WEBOTS_HOME}/include/controller/cpp")

add_library(wnav_driver SHARED src/WnavDriver.cpp)
target_include_directories(wnav_driver PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${WEBOTS_INCLUDE})
target_link_libraries(wnav_driver PUBLIC
  webots_ros2_driver::webots_ros2_driver
  rclcpp::rclcpp
  tf2_ros::tf2_ros
  ${geometry_msgs_TARGETS}
  ${nav_msgs_TARGETS}
  ${sensor_msgs_TARGETS})
target_include_directories(wnav_driver PUBLIC ${WEBOTS_INCLUDE}/webots)
target_link_directories(wnav_driver PUBLIC "$ENV{WEBOTS_HOME}/lib/controller")
target_link_libraries(wnav_driver PUBLIC Controller)

install(TARGETS wnav_driver
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include)
pluginlib_export_plugin_description_file(webots_ros2_driver wnav_driver.xml)

ament_export_include_directories(include)
ament_export_libraries(wnav_driver)
ament_package()
