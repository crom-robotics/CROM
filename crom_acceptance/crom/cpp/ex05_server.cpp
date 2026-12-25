#include "crom/crom.hpp"
#include "crom/example_interfaces/srv/add_two_ints.hpp"

using crom::example_interfaces::srv::AddTwoInts;

class Adder : public crom::Component
{
public:
  Adder()
  : crom::Component("adder")
  {
    service_ = serve<AddTwoInts>("/add_two_ints");
    schedule(crom::on_request(service_));  // no clock: it runs when a request comes
  }

  void step(crom::Cycle &) override
  {
    service_.serve(
      [this](const AddTwoInts::Request & request) {
        AddTwoInts::Response response;
        response.sum = request.a + request.b;
        info("%ld + %ld = %ld", request.a, request.b, response.sum);
        return response;
      });
  }

private:
  crom::Server<AddTwoInts> service_;
};

int main(int argc, char ** argv)
{
  crom::init(argc, argv);
  Adder adder;
  adder.run();  // until Ctrl-C
  return 0;
}
