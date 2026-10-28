cmake_minimum_required(VERSION 3.8)
project(im920s_bridge)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()
set(CMAKE_CXX_STANDARD 17)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)

include_directories(include)

add_executable(im920s_tx src/tx_node.cpp)
ament_target_dependencies(im920s_tx rclcpp sensor_msgs std_msgs)

add_executable(im920s_rx src/rx_node.cpp)
ament_target_dependencies(im920s_rx rclcpp sensor_msgs std_msgs)

install(TARGETS im920s_tx im920s_rx DESTINATION lib/${PROJECT_NAME})

ament_package()
