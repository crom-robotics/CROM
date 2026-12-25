#include <string>

#include "crom/crom.hpp"

// A component that says hello at its own rate.
class Ticker : public crom::Component
{
public:
  Ticker(const std::string & name, double hz)
  : crom::Component(name)
  {
    schedule(crom::hz(hz));
  }

  void step(crom::Cycle &) override {info("Tick %d", ++count_);}

private:
  int count_ = 0;
};

int main(int argc, char ** argv)
{
  crom::init(argc, argv);
  Ticker slow("slow", 1.0);
  Ticker medium("medium", 2.0);
  Ticker fast("fast", 5.0);
  crom::run(slow, medium, fast);  // each at its rate, in its own thread
  return 0;
}
