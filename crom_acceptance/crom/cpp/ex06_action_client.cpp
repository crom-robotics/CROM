#include <cstdint>
#include <string>
#include <vector>

#include "crom/crom.hpp"
#include "crom/example_interfaces/action/fibonacci.hpp"

using crom::example_interfaces::action::Fibonacci;

std::string text(const std::vector<std::int32_t> & sequence)
{
  std::string out;
  for (auto n : sequence) {
    out += std::to_string(n) + " ";
  }
  return out;
}

class FibonacciClient : public crom::Component
{
public:
  explicit FibonacciClient(int order)
  : crom::Component("fibonacci_client"), order_(order)
  {
    fibonacci_ = action_client<Fibonacci>("/fibonacci");
  }

  // Send the goal once the server is there, then look at how it goes: never waits.
  void step(crom::Cycle & cycle) override
  {
    if (!sent_) {
      if (fibonacci_.server_ready()) {
        Fibonacci::Goal goal;
        goal.order = order_;
        info("Sending goal: order %d", order_);
        fibonacci_.send(goal);
        sent_ = true;
      }
      return;
    }
    if (auto feedback = fibonacci_.feedback()) {
      info("Feedback: %s", text(feedback->sequence).c_str());
    }
    if (auto outcome = fibonacci_.result()) {
      info("Result: %s", text(outcome->result.sequence).c_str());
      cycle.stop();  // done: the run ends
    }
  }

private:
  crom::ActionClient<Fibonacci> fibonacci_;
  int order_;
  bool sent_ = false;
};

int main(int argc, char ** argv)
{
  crom::init(argc, argv);
  FibonacciClient client(8);
  client.run(crom::hz(10.0));  // until the result comes
  return 0;
}
