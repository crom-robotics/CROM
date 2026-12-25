#include <chrono>
#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"

using namespace std::chrono_literals;

// A node that says hello at its own rate.
class Ticker : public rclcpp::Node
{
public:
  Ticker(const std::string & name, std::chrono::milliseconds period)
  : Node(name)
  {
    timer_ = create_wall_timer(period, [this]() {RCLCPP_INFO(get_logger(), "Tick %d", ++count_);});
  }

private:
  rclcpp::TimerBase::SharedPtr timer_;
  int count_ = 0;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto slow = std::make_shared<Ticker>("slow", 1000ms);   // 1 Hz
  auto medium = std::make_shared<Ticker>("medium", 500ms);  // 2 Hz
  auto fast = std::make_shared<Ticker>("fast", 200ms);    // 5 Hz

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(slow);
  executor.add_node(medium);
  executor.add_node(fast);
  executor.spin();
  rclcpp::shutdown();
  return 0;
}
