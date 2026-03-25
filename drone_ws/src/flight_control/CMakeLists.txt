cmake_minimum_required(VERSION 3.5)
project(flight_control)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)

add_executable(hold_position_node src/hold_position_node.cpp)
ament_target_dependencies(hold_position_node rclcpp geometry_msgs)

install(TARGETS
  hold_position_node
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
