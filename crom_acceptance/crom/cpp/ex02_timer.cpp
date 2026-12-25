#include "crom/crom.hpp"

class Hello : public crom::Component
{
public:
  Hello()
  : crom::Component("hello") {}

  // Its step: what it does in each cycle of run().
  void step(crom::Cycle &) override {info("Hello %d", ++count_);}

private:
  int count_ = 0;
};

int main(int argc, char ** argv)
{
  crom::init(argc, argv);
  Hello node;
  node.run(crom::hz(2.0));  // until Ctrl-C
  return 0;
}
