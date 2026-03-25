cmake_minimum_required(VERSION 3.5)
project(px4_bridge)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)

add_executable(px4_bridge_node src/px4_bridge_node.cpp)
ament_target_dependencies(px4_bridge_node rclcpp)

install(TARGETS
  px4_bridge_node
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
