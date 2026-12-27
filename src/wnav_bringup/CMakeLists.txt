cmake_minimum_required(VERSION 3.16)
project(wnav_bringup)

find_package(ament_cmake REQUIRED)

install(DIRECTORY worlds resource config launch maps DESTINATION share/${PROJECT_NAME})

ament_package()
