#include <memory>
#include <string>

#include "example_interfaces/action/fibonacci.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

using Fibonacci = example_interfaces::action::Fibonacci;
using GoalHandle = rclcpp_action::ClientGoalHandle<Fibonacci>;
using namespace std::chrono_literals;

std::string text(const std::vector<int32_t> & sequence)
{
  std::string out;
  for (auto n : sequence) {
    out += std::to_string(n) + " ";
  }
  return out;
}

class FibonacciClient : public rclcpp::Node
{
public:
  FibonacciClient()
  : Node("fibonacci_client")
  {
    client_ = rclcpp_action::create_client<Fibonacci>(this, "fibonacci");
  }

  void send_goal(int order)
  {
    if (!client_->wait_for_action_server(10s)) {
      RCLCPP_ERROR(get_logger(), "No server");
      rclcpp::shutdown();
      return;
    }
    Fibonacci::Goal goal;
    goal.order = order;
    rclcpp_action::Client<Fibonacci>::SendGoalOptions options;
    options.feedback_callback =
      [this](GoalHandle::SharedPtr, const std::shared_ptr<const Fibonacci::Feedback> feedback) {
        RCLCPP_INFO(get_logger(), "Feedback: %s", text(feedback->sequence).c_str());
      };
    options.result_callback = [this](const GoalHandle::WrappedResult & result) {
        RCLCPP_INFO(get_logger(), "Result: %s", text(result.result->sequence).c_str());
        rclcpp::shutdown();  // done: end the program
      };
    RCLCPP_INFO(get_logger(), "Sending goal: order %d", order);
    client_->async_send_goal(goal, options);
  }

private:
  rclcpp_action::Client<Fibonacci>::SharedPtr client_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<FibonacciClient>();
  node->send_goal(8);
  rclcpp::spin(node);
  return 0;
}
