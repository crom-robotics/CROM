#include "crom/crom.hpp"

int main(int argc, char ** argv)
{
  crom::init(argc, argv);
  crom::Component node("idle");
  crom::run(node);  // no activity: alive until Ctrl-C
  return 0;
}
