#include <chrono>
#include <functional>
#include <memory>

#include "example_interfaces/srv/add_two_ints.hpp"
#include "rclcpp/rclcpp.hpp"

using example_interfaces::srv::AddTwoInts;
using namespace std::chrono_literals;

class Asker : public rclcpp::Node
{
public:
  Asker()
  : Node("asker")
  {
    client_ = create_client<AddTwoInts>("add_two_ints");
    timer_ = create_wall_timer(1s, std::bind(&Asker::ask, this));
  }

private:
  // Once per second: ask, and take the answer in a callback.
  void ask()
  {
    if (!client_->service_is_ready()) {
      RCLCPP_INFO(get_logger(), "Waiting for the server");
      return;
    }
    auto request = std::make_shared<AddTwoInts::Request>();
    request->a = ++count_;
    request->b = 10;
    client_->async_send_request(
      request, [this](rclcpp::Client<AddTwoInts>::SharedFuture answer) {
        RCLCPP_INFO(get_logger(), "The sum is %ld", answer.get()->sum);
      });
  }

  rclcpp::Client<AddTwoInts>::SharedPtr client_;
  rclcpp::TimerBase::SharedPtr timer_;
  int count_ = 0;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<Asker>());
  rclcpp::shutdown();
  return 0;
}
