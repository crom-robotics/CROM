#include "crom/crom.hpp"

class Blinker : public crom::Component
{
public:
  Blinker()
  : crom::Component("blinker")
  {
    start_in(crom::State::Unconfigured);
  }

  // The step: runs only while active.
  void step(crom::Cycle &) override {info("Active");}

  // Its code for each transition: transition() and the run call it.
  bool on_transition(crom::Transition transition) override
  {
    info("on_%s", crom::to_string(transition).c_str());
    return true;
  }
};

int main(int argc, char ** argv)
{
  crom::init(argc, argv);
  Blinker node;
  node.transition(crom::Transition::Configure);
  node.transition(crom::Transition::Activate);

  node.run(crom::hz(1.0));  // goes on from active, until Ctrl-C

  node.transition(crom::Transition::Deactivate);
  node.transition(crom::Transition::Shutdown);
  node.info("State: %s", crom::to_string(node.state()).c_str());
  return 0;
}
