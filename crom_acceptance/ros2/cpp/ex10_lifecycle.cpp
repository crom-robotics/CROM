#include <chrono>
#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"

using namespace std::chrono_literals;
using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

class Blinker : public rclcpp_lifecycle::LifecycleNode
{
public:
  Blinker()
  : LifecycleNode("blinker") {}

  CallbackReturn on_configure(const rclcpp_lifecycle::State &) override
  {
    RCLCPP_INFO(get_logger(), "on_configure");
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_activate(const rclcpp_lifecycle::State &) override
  {
    RCLCPP_INFO(get_logger(), "on_activate");
    timer_ = create_wall_timer(1s, [this]() {RCLCPP_INFO(get_logger(), "Active");});
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_deactivate(const rclcpp_lifecycle::State &) override
  {
    RCLCPP_INFO(get_logger(), "on_deactivate");
    timer_.reset();
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_shutdown(const rclcpp_lifecycle::State & from) override
  {
    RCLCPP_INFO(get_logger(), "on_shutdown (from %s)", from.label().c_str());
    timer_.reset();
    return CallbackReturn::SUCCESS;
  }

private:
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<Blinker>();

  // Ctrl-C: to Finalized while the context is still valid.
  rclcpp::contexts::get_global_default_context()->add_pre_shutdown_callback(
    [node]() {
      node->deactivate();
      node->shutdown();
      RCLCPP_INFO(node->get_logger(), "State: %s", node->get_current_state().label().c_str());
    });

  RCLCPP_INFO(node->get_logger(), "State: %s", node->get_current_state().label().c_str());
  node->configure();
  node->activate();
  RCLCPP_INFO(node->get_logger(), "State: %s", node->get_current_state().label().c_str());

  rclcpp::spin(node->get_node_base_interface());
  rclcpp::shutdown();
  return 0;
}
