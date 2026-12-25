#include <functional>
#include <memory>

#include "example_interfaces/srv/add_two_ints.hpp"
#include "rclcpp/rclcpp.hpp"

using example_interfaces::srv::AddTwoInts;
using std::placeholders::_1;
using std::placeholders::_2;

class Adder : public rclcpp::Node
{
public:
  Adder()
  : Node("adder")
  {
    service_ = create_service<AddTwoInts>(
      "add_two_ints", std::bind(&Adder::add, this, _1, _2));
  }

private:
  void add(
    const AddTwoInts::Request::SharedPtr request, AddTwoInts::Response::SharedPtr response)
  {
    response->sum = request->a + request->b;
    RCLCPP_INFO(get_logger(), "%ld + %ld = %ld", request->a, request->b, response->sum);
  }

  rclcpp::Service<AddTwoInts>::SharedPtr service_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<Adder>());
  rclcpp::shutdown();
  return 0;
}
