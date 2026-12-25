#include <cstdint>
#include <vector>

#include "crom/crom.hpp"
#include "crom/example_interfaces/action/fibonacci.hpp"

using crom::example_interfaces::action::Fibonacci;

class FibonacciServer : public crom::Component
{
public:
  FibonacciServer()
  : crom::Component("fibonacci_server")
  {
    fibonacci_ = serve_action<Fibonacci>("/fibonacci");
  }

  // No thread and no callbacks: each step moves the goal one number forward.
  void step(crom::Cycle &) override
  {
    const auto * goal = fibonacci_.goal();
    if (goal == nullptr) {
      return;
    }
    if (fibonacci_.started()) {
      info("Goal: order %d", goal->order);
      sequence_ = {0, 1};
    }
    Fibonacci::Result result;
    result.sequence = sequence_;
    if (fibonacci_.stop_requested()) {
      fibonacci_.canceled(result);
    } else if (sequence_.size() > static_cast<std::size_t>(goal->order)) {
      fibonacci_.succeed(result);
      info("Goal succeeded");
    } else {
      sequence_.push_back(sequence_[sequence_.size() - 1] + sequence_[sequence_.size() - 2]);
      Fibonacci::Feedback feedback;
      feedback.sequence = sequence_;
      fibonacci_.feedback(feedback);
    }
  }

private:
  crom::ActionServer<Fibonacci> fibonacci_;
  std::vector<std::int32_t> sequence_;
};

int main(int argc, char ** argv)
{
  crom::init(argc, argv);
  FibonacciServer server;
  server.run(crom::hz(2.0));  // one number every half second, until Ctrl-C
  return 0;
}
