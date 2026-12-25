#include "crom/crom.hpp"
#include "crom/example_interfaces/srv/add_two_ints.hpp"

using crom::example_interfaces::srv::AddTwoInts;

class Asker : public crom::Component
{
public:
  Asker()
  : crom::Component("asker")
  {
    service_ = client<AddTwoInts>("/add_two_ints");
  }

  // Each cycle (once per second): take the answer to the last request, and ask again.
  void step(crom::Cycle &) override
  {
    if (auto response = service_.answer()) {
      info("The sum is %ld", response->sum);
    }
    if (!service_.server_ready()) {
      info("Waiting for the server");
      return;
    }
    AddTwoInts::Request request;
    request.a = ++count_;
    request.b = 10;
    service_.call(request);  // never waits
  }

private:
  crom::Client<AddTwoInts> service_;
  int count_ = 0;
};

int main(int argc, char ** argv)
{
  crom::init(argc, argv);
  Asker asker;
  asker.run(crom::hz(1.0));  // until Ctrl-C
  return 0;
}
