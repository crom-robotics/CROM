#include <memory>

#include "rclcpp/rclcpp.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("idle");
  rclcpp::spin(node);  // until Ctrl-C
  rclcpp::shutdown();
  return 0;
}
