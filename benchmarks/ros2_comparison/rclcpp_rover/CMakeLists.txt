cmake_minimum_required(VERSION 3.16)
project(rclcpp_rover CXX)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)

add_executable(rover rover.cpp)
target_link_libraries(rover rclcpp::rclcpp ${sensor_msgs_TARGETS} ${geometry_msgs_TARGETS})
