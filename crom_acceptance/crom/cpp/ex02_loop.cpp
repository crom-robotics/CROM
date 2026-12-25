#include "crom/crom.hpp"

int main(int argc, char ** argv)
{
  crom::init(argc, argv);
  crom::Component node("hello");

  crom::Rate rate(2.0);  // 2 Hz: every half second, without drift
  int count = 0;
  while (crom::ok()) {
    node.info("Hello %d", ++count);
    rate.sleep();
  }
  return 0;
}
