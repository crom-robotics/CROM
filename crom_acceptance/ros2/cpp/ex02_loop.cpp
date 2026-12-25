#include <memory>

#include "rclcpp/rclcpp.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("hello");

  rclcpp::Rate rate(2.0);  // 2 Hz: every half second
  int count = 0;
  while (rclcpp::ok()) {
    RCLCPP_INFO(node->get_logger(), "Hello %d", ++count);
    rate.sleep();
  }
  rclcpp::shutdown();
  return 0;
}
