cmake_minimum_required(VERSION 3.16)
project(break_rover CXX)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)

add_executable(rover rover.cpp)
target_link_libraries(rover rclcpp::rclcpp ${sensor_msgs_TARGETS} ${geometry_msgs_TARGETS})

add_library(break_rover_hardware SHARED hardware.cpp)
target_link_libraries(break_rover_hardware hardware_interface::hardware_interface pluginlib::pluginlib)
pluginlib_export_plugin_description_file(hardware_interface hardware_plugin.xml)

install(TARGETS rover DESTINATION lib/${PROJECT_NAME})
install(TARGETS break_rover_hardware DESTINATION lib)
ament_package()
