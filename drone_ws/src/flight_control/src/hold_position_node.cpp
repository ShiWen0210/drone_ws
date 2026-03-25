#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>

class HoldPosition : public rclcpp::Node
{
public:
  HoldPosition(): Node("hold_position") {
    RCLCPP_INFO(get_logger(), "hold_position node started");
    // TODO: subscribe to position estimate (e.g., from SLAM / odom) and send setpoints
  }
};

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<HoldPosition>());
  rclcpp::shutdown();
  return 0;
}
