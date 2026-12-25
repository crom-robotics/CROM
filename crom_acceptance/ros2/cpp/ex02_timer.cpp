#include <chrono>
#include <memory>

#include "rclcpp/rclcpp.hpp"

using namespace std::chrono_literals;

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("hello");

  int count = 0;
  auto timer = node->create_wall_timer(
    500ms, [&]() {RCLCPP_INFO(node->get_logger(), "Hello %d", ++count);});

  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
