cmake_minimum_required(VERSION 3.8)
project(robot2026)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17) # std::clampを使用するためC++17以上が必要
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)

# 実行ファイルのビルド設定
add_executable(omni_node src/omni_node.cpp)
ament_target_dependencies(omni_node rclcpp sensor_msgs std_msgs)

add_executable(hassya_node src/hassya_node.cpp)
ament_target_dependencies(hassya_node rclcpp sensor_msgs std_msgs)

# インストール設定（ros2 run で実行できるようにする）
install(TARGETS
  omni_node
  hassya_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
