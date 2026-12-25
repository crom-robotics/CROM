#include "crom/crom.hpp"
#include "crom/std_msgs/msg/string.hpp"

using crom::std_msgs::msg::String;

class Listener : public crom::Component
{
public:
  Listener()
  : crom::Component("listener")
  {
    chatter_ = connect_in<String>("/chatter");
    schedule(crom::on_new_data(chatter_));  // no clock: it runs when /chatter has new data
  }

  void step(crom::Cycle &) override
  {
    chatter_.drain(
      [this](const String & message, const crom::SampleInfo &) {
        info("I heard: '%s'", message.data.c_str());
      });
  }

private:
  crom::In<String> chatter_;
};

int main(int argc, char ** argv)
{
  crom::init(argc, argv);
  Listener listener;
  listener.run();  // until Ctrl-C
  return 0;
}
