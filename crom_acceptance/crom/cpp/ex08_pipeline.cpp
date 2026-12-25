#include "crom/crom.hpp"
#include "crom/std_msgs/msg/int32.hpp"

using crom::std_msgs::msg::Int32;

// 10 Hz: publishes a count on /numbers.
class Producer : public crom::Component
{
public:
  Producer()
  : crom::Component("producer")
  {
    numbers_ = connect_out<Int32>("/numbers");
    schedule(crom::hz(10.0));
  }

  void step(crom::Cycle &) override
  {
    Int32 message;
    message.data = ++count_;
    numbers_.set(message);
  }

private:
  crom::Out<Int32> numbers_;
  int count_ = 0;
};

// Runs when /numbers has data: publishes the double on /doubled.
class Doubler : public crom::Component
{
public:
  Doubler()
  : crom::Component("doubler")
  {
    numbers_ = connect_in<Int32>("/numbers");
    doubled_ = connect_out<Int32>("/doubled");
    schedule(crom::on_new_data(numbers_));
  }

  void step(crom::Cycle &) override
  {
    numbers_.drain(
      [this](const Int32 & number, const crom::SampleInfo &) {
        Int32 doubled;
        doubled.data = 2 * number.data;
        doubled_.set(doubled);
      });
  }

private:
  crom::In<Int32> numbers_;
  crom::Out<Int32> doubled_;
};

// Runs when /doubled has data: prints it.
class Printer : public crom::Component
{
public:
  Printer()
  : crom::Component("printer")
  {
    doubled_ = connect_in<Int32>("/doubled");
    schedule(crom::on_new_data(doubled_));
  }

  void step(crom::Cycle &) override
  {
    doubled_.drain(
      [this](const Int32 & doubled, const crom::SampleInfo &) {info("Got %d", doubled.data);});
  }

private:
  crom::In<Int32> doubled_;
};

int main(int argc, char ** argv)
{
  crom::init(argc, argv);
  Producer producer;
  Doubler doubler;
  Printer printer;
  crom::run(producer, doubler, printer);  // three threads; doubler and printer sleep until data
  return 0;
}
