cmake_minimum_required(VERSION 3.16)
project(wnav_driver)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rosgraph_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(pluginlib REQUIRED)
find_package(webots_ros2_driver REQUIRED)

# The Webots controller library is what a plugin calls to move a motor and read a sensor. It ships
# with the simulator, not with ROS, so its location comes from WEBOTS_HOME.
if(NOT DEFINED ENV{WEBOTS_HOME})
  message(FATAL_ERROR "WEBOTS_HOME is not set: the Webots controller library is needed to build a plugin")
endif()
set(WEBOTS_CPP "$ENV{WEBOTS_HOME}/include/controller/cpp")

add_library(wnav_driver SHARED src/WnavDriver.cpp)

target_include_directories(wnav_driver PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_include_directories(wnav_driver PUBLIC ${WEBOTS_CPP} ${WEBOTS_CPP}/webots)

# One keyword signature for every link call on this target: ament_target_dependencies uses the
# keyword form, and mixing it with the plain form is what stopped the first two builds.
ament_target_dependencies(wnav_driver PUBLIC
  rclcpp
  geometry_msgs
  nav_msgs
  rosgraph_msgs
  sensor_msgs
  tf2_ros
  webots_ros2_driver
  pluginlib)
target_link_directories(wnav_driver PUBLIC "$ENV{WEBOTS_HOME}/lib/controller")
target_link_libraries(wnav_driver PUBLIC Controller)

# libController.so lives in the simulator, not in a system path, and the plugin is dlopen'd by the
# driver's controller process, which does not inherit Webots' own library path. Without this rpath
# the plugin fails to load with "libController.so: cannot open shared object file", which reads like
# a pluginlib registration fault and is not one.
set_target_properties(wnav_driver PROPERTIES
  BUILD_RPATH "$ENV{WEBOTS_HOME}/lib/controller"
  INSTALL_RPATH "$ENV{WEBOTS_HOME}/lib/controller")

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_plugin_loads test/test_plugin_loads.cpp)
  target_link_libraries(test_plugin_loads wnav_driver)
  # The odometry arithmetic needs no simulator, no plugin and no controller library: it is a header
  # and a test, so it runs in a millisecond and fails when the maths changes.
  ament_add_gtest(test_differential_drive test/test_differential_drive.cpp)
  target_include_directories(test_differential_drive PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
endif()

install(TARGETS wnav_driver
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include)
pluginlib_export_plugin_description_file(webots_ros2_driver wnav_driver.xml)

ament_export_include_directories(include)
ament_export_libraries(wnav_driver)
ament_package()
