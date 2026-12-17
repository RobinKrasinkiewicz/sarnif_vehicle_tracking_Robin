cmake_minimum_required(VERSION 3.8)
project(bank_angle_monitor)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(px4_msgs REQUIRED)
find_package(std_msgs REQUIRED)

add_executable(bank_angle_node src/bank_angle_node.cpp)

ament_target_dependencies(bank_angle_node
  rclcpp
  px4_msgs
  std_msgs
)

install(TARGETS
  bank_angle_node
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
