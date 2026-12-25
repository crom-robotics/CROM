#include <chrono>
#include <functional>
#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/int32.hpp"

using std_msgs::msg::Int32;
using std::placeholders::_1;
using namespace std::chrono_literals;

// 10 Hz: publishes a count on /numbers.
class Producer : public rclcpp::Node
{
public:
  Producer()
  : Node("producer")
  {
    publisher_ = create_publisher<Int32>("numbers", 10);
    timer_ = create_wall_timer(100ms, std::bind(&Producer::produce, this));
  }

private:
  void produce()
  {
    Int32 message;
    message.data = ++count_;
    publisher_->publish(message);
  }

  rclcpp::Publisher<Int32>::SharedPtr publisher_;
  rclcpp::TimerBase::SharedPtr timer_;
  int count_ = 0;
};

// Takes /numbers, publishes the double on /doubled.
class Doubler : public rclcpp::Node
{
public:
  Doubler()
  : Node("doubler")
  {
    publisher_ = create_publisher<Int32>("doubled", 10);
    subscription_ = create_subscription<Int32>(
      "numbers", 10, std::bind(&Doubler::on_number, this, _1));
  }

private:
  void on_number(const Int32 & number)
  {
    Int32 doubled;
    doubled.data = 2 * number.data;
    publisher_->publish(doubled);
  }

  rclcpp::Publisher<Int32>::SharedPtr publisher_;
  rclcpp::Subscription<Int32>::SharedPtr subscription_;
};

// Takes /doubled and prints it.
class Printer : public rclcpp::Node
{
public:
  Printer()
  : Node("printer")
  {
    subscription_ = create_subscription<Int32>(
      "doubled", 10, std::bind(&Printer::on_doubled, this, _1));
  }

private:
  void on_doubled(const Int32 & doubled)
  {
    RCLCPP_INFO(get_logger(), "Got %d", doubled.data);
  }

  rclcpp::Subscription<Int32>::SharedPtr subscription_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::executors::MultiThreadedExecutor executor;
  auto producer = std::make_shared<Producer>();
  auto doubler = std::make_shared<Doubler>();
  auto printer = std::make_shared<Printer>();
  executor.add_node(producer);
  executor.add_node(doubler);
  executor.add_node(printer);
  executor.spin();
  rclcpp::shutdown();
  return 0;
}
