#include <string>

#include "crom/crom.hpp"
#include "crom/std_msgs/msg/string.hpp"

using crom::std_msgs::msg::String;

class Talker : public crom::Component
{
public:
  Talker()
  : crom::Component("talker")
  {
    chatter_ = connect_out<String>("/chatter");
  }

  // Its step: what it does in each cycle of run().
  void step(crom::Cycle &) override
  {
    String message;
    message.data = "Hello World: " + std::to_string(++count_);
    info("Publishing: '%s'", message.data.c_str());
    chatter_.set(message);
  }

private:
  crom::Out<String> chatter_;
  int count_ = 0;
};

int main(int argc, char ** argv)
{
  crom::init(argc, argv);
  Talker talker;
  talker.run(crom::hz(2.0));  // until Ctrl-C
  return 0;
}
