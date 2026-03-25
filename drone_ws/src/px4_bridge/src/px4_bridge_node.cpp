#include <rclcpp/rclcpp.hpp>

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("px4_bridge");
  RCLCPP_INFO(node->get_logger(), "px4_bridge node started");
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
