// Copyright 2026 Intelligent Robotics Lab
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

// A cell of the matrix of D-173 in C++: `matrix_cpp <feature> <model>`.

#include <chrono>
#include <cstdio>
#include <functional>
#include <iostream>
#include <map>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "crom/crom.hpp"
#include "crom/example_interfaces/action/fibonacci.hpp"
#include "crom/example_interfaces/srv/add_two_ints.hpp"
#include "crom/std_msgs/msg/string.hpp"
#include "matrix_table.hpp"

using crom::example_interfaces::action::Fibonacci;
using crom::example_interfaces::srv::AddTwoInts;
using String = crom::std_msgs::msg::String;
using namespace std::chrono_literals;

namespace
{

// What a model can make for a feature: triggers of the component, or of the chain.
struct Context
{
  std::function<crom::Trigger(const std::string &)> trigger;
};

// What a feature puts in the step; the model decides how the step runs.
struct Feature
{
  virtual ~Feature() = default;
  double clock = 20.0;
  bool two_steps = false;
  bool ends_by_error = false;
  std::string start;
  // The ports of the step, each said to a schedule or to a chain.
  using Declare = std::function<void (crom::Schedule &)>;
  std::vector<Declare> pictured, written, data, servers, of_ports, helper_written;
  crom::Inputs all, helper_all, ports_of;
  std::vector<std::string> topics_of;
  std::vector<crom::Trigger> on, helper_raises;
  std::function<double()> rate;
  crom::Out<String> out;

  template<typename P>
  void picture(P & port)
  {
    pictured.push_back([&port](crom::Schedule & s) {s.inputs(port);});
    all.add(port);
  }
  template<typename P>
  void write(P & port)
  {
    written.push_back([&port](crom::Schedule & s) {s.outputs(port);});
    all.add(port);
  }
  template<typename P>
  void wake_on(P & input)
  {
    data.push_back([&input](crom::Schedule & s) {s.on_new_data(input);});
    all.add(input);
  }
  template<typename P>
  void serve_on(P & server)
  {
    servers.push_back([&server](crom::Schedule & s) {s.on_request(server);});
    all.add(server);
  }
  template<typename P>
  void wake_on_unowned(P & input)
  {
    of_ports.push_back([&input](crom::Schedule & s) {s.on_new_data_of(input);});
    ports_of.add(input);
  }
  template<typename P>
  void helper_write(P & port)
  {
    helper_written.push_back([&port](crom::Schedule & s) {s.outputs(port);});
    helper_all.add(port);
  }

  virtual void ports(crom::Component &, Context &) {}
  virtual void step(crom::Cycle &) {}
  virtual void helper(crom::Cycle &) {}
  virtual void before_run(crom::Component &) {}
  virtual bool on_transition(crom::Transition t)
  {
    std::printf("T %s\n", crom::to_string(t).c_str());
    std::fflush(stdout);
    return true;
  }
  void say(const std::string & text)
  {
    String message;
    message.data = text;
    out.set(message);
  }
};

std::string text_of(const String * message) {return message ? message->data : "None";}

struct Topic : Feature
{
  crom::In<String> in;
  void ports(crom::Component & c, Context &) override {in = c.connect_in<String>("/m/in"); picture(in);}
  void step(crom::Cycle &) override
  {
    if (const auto * value = in.get()) {say("echo " + value->data);}
  }
};

struct Drain : Feature
{
  crom::In<String> in;
  void ports(crom::Component & c, Context &) override {in = c.connect_in<String>("/m/in"); picture(in);}
  void step(crom::Cycle &) override
  {
    in.drain([this](const String & m, const crom::SampleInfo &) {say("got " + m.data);});
  }
};

struct Service : Feature
{
  crom::Server<AddTwoInts> server;
  void ports(crom::Component & c, Context &) override {server = c.serve<AddTwoInts>("/m/add"); write(server);}
  void step(crom::Cycle &) override
  {
    server.serve([](const AddTwoInts::Request & r) {
        AddTwoInts::Response response;
        response.sum = r.a + r.b;
        return response;
      });
  }
};

struct Action : Feature
{
  crom::ActionServer<Fibonacci> server;
  std::vector<std::int32_t> sequence;
  void ports(crom::Component & c, Context &) override
  {
    server = c.serve_action<Fibonacci>("/m/fib");
    write(server);
  }
  void step(crom::Cycle &) override
  {
    const auto * goal = server.goal();
    if (goal == nullptr) {return;}
    if (server.started()) {sequence = {0, 1};}
    if (static_cast<std::int32_t>(sequence.size()) > goal->order) {
      Fibonacci::Result result;
      result.sequence.assign(sequence.begin(), sequence.begin() + goal->order + 1);
      server.succeed(result);
    } else {
      Fibonacci::Feedback news;
      news.sequence = sequence;
      server.feedback(news);
      sequence.push_back(sequence[sequence.size() - 1] + sequence[sequence.size() - 2]);
    }
  }
};

struct Parameter : Feature
{
  crom::Param<double> gain;
  void ports(crom::Component & c, Context &) override {gain = c.param("gain", 1.0);}
  void step(crom::Cycle &) override
  {
    char text[64];
    std::snprintf(text, sizeof(text), "gain %.1f", gain.get());
    say(text);
  }
};

struct RateParam : Feature
{
  crom::Param<double> param;
  RateParam() {clock = 50.0;}
  void ports(crom::Component & c, Context &) override
  {
    param = c.param("rate", 5.0);
    rate = [this] {return param.get();};
  }
  void step(crom::Cycle & cycle) override {say("tick " + std::to_string(cycle.now().nanoseconds()));}
};

std::string x_of(const crom::StampedTransform & found)
{
  char text[32];
  std::snprintf(text, sizeof(text), "%.3f", found.transform.translation[0]);
  return text;
}

struct Tf : Feature
{
  crom::Tf tf;
  void ports(crom::Component & c, Context &) override {tf = c.tf();}
  void step(crom::Cycle &) override
  {
    if (const auto found = tf.latest("odom", "base")) {say("tf " + x_of(*found));}
  }
};

struct TfView : Feature
{
  crom::Tf tf;
  void ports(crom::Component & c, Context &) override {tf = c.tf();}
  void step(crom::Cycle &) override
  {
    const auto first = tf.latest("odom", "base");
    std::this_thread::sleep_for(120ms);
    const auto second = tf.latest("odom", "base");
    if (first && second) {say("view " + x_of(*first) + " " + x_of(*second));}
  }
};

struct Lifecycle : Feature
{
  int steps = 0;
  Lifecycle() {start = "inactive";}
  // By hand, before the run: the component's own code makes it.
  void before_run(crom::Component & c) override {c.transition(crom::Transition::Configure);}
  void step(crom::Cycle &) override {say("active " + std::to_string(++steps));}
};

struct LifecycleError : Feature
{
  LifecycleError() {ends_by_error = true;}
  bool on_transition(crom::Transition t) override
  {
    Feature::on_transition(t);
    if (t == crom::Transition::Configure) {throw std::runtime_error("no device");}
    return true;
  }
  void step(crom::Cycle &) override {say("stepped");}
};

struct Modes : Feature
{
  std::optional<crom::Modes> modes;
  std::optional<crom::ModeRequest> asked;
  int steps = 0;
  void before_run(crom::Component & c) override {modes.emplace(c.modes());}
  void step(crom::Cycle & cycle) override
  {
    if (++steps == 5) {
      asked.emplace(modes->set("degraded", "the matrix"));
      say("asked degraded");
    }
    if (steps > 5 && cycle.mode_changed()) {say("mode_changed");}
  }
};

struct SharedState : Feature
{
  crom::Shared<std::string> state{"state"};
  crom::Mailbox<std::string> notices{"notices", 64};
  crom::SharedWriter<std::string> writer = state.writer();
  crom::SharedReader<std::string> reader = state.reader();
  crom::MailboxSender<std::string> sender = notices.sender();
  crom::MailboxReceiver<std::string> receiver = notices.receiver();
  int count = 0;
  SharedState() {two_steps = true;}
  void ports(crom::Component &, Context &) override
  {
    picture(reader);
    picture(receiver);
    helper_write(writer);
    helper_write(sender);
  }
  void helper(crom::Cycle &) override
  {
    ++count;
    writer.publish("s" + std::to_string(count));
    sender.send("n" + std::to_string(count));
  }
  void step(crom::Cycle &) override
  {
    if (const std::string * value = reader.get()) {say("shared " + *value);}
    receiver.drain([this](const std::string & notice) {say("notice " + notice);});
  }
};

struct TriggerData : Feature
{
  crom::In<String> in;
  TriggerData() {clock = 1.0;}
  void ports(crom::Component & c, Context &) override {in = c.connect_in<String>("/m/in"); wake_on(in);}
  void step(crom::Cycle &) override
  {
    if (const auto * value = in.get()) {say("seen " + value->data);}
  }
};

struct TriggerPort : Feature
{
  crom::In<String> in;
  TriggerPort() {clock = 1.0;}
  void ports(crom::Component & c, Context &) override {in = c.connect_in<String>("/m/in"); wake_on_unowned(in);}
  void step(crom::Cycle &) override
  {
    in.drain([this](const String & m, const crom::SampleInfo &) {say("seen " + m.data);});
  }
};

struct TriggerTopic : TriggerPort
{
  void ports(crom::Component & c, Context &) override {in = c.connect_in<String>("/m/in"); topics_of = {"/m/in"};}
};

struct TriggerNamed : Feature
{
  crom::Trigger news;
  int count = 0;
  TriggerNamed() {clock = 1.0; two_steps = true;}
  void ports(crom::Component &, Context & ctx) override
  {
    news = ctx.trigger("news");
    on.push_back(news);
    helper_raises.push_back(news);
  }
  void helper(crom::Cycle &) override {news.raise();}
  void step(crom::Cycle &) override {say("woken " + std::to_string(++count));}
};

struct TriggerRequest : Service
{
  TriggerRequest() {clock = 1.0;}
  void ports(crom::Component & c, Context &) override {server = c.serve<AddTwoInts>("/m/add"); serve_on(server);}
};

struct MaxAge : Feature
{
  crom::In<String> in;
  void ports(crom::Component & c, Context &) override
  {
    in = c.connect_in<String>("/m/in");
    in.set_max_age(200ms);
    picture(in);
  }
  void step(crom::Cycle & cycle) override
  {
    const auto * value = in.get();
    const auto info = in.info();
    const auto age = info ? (cycle.now() - info->stamp).nanoseconds() / 1000000 : -1;
    say("fresh " + text_of(value) + " " + std::to_string(age));
  }
};

struct ValidFor : Feature
{
  crom::In<String> in;
  void ports(crom::Component & c, Context &) override {in = c.connect_in<String>("/m/in"); picture(in);}
  // Held once the message expired: a step never sees it after that.
  void step(crom::Cycle & cycle) override
  {
    say("valid " + text_of(in.get()) + " " + std::to_string(cycle.now().nanoseconds()));
  }
};

struct Integrity : Feature
{
  crom::In<String> in;
  void ports(crom::Component & c, Context &) override
  {
    in = c.connect_in<String>("/m/in", crom::Options{}.with_integrity());
    picture(in);
  }
  void step(crom::Cycle &) override {say("integrity " + text_of(in.get()) + " " + std::to_string(in.refused()));}
};

struct Acceptance : Feature
{
  crom::In<String> in;
  void ports(crom::Component & c, Context &) override {in = c.connect_in<String>("/m/in"); picture(in);}
  void step(crom::Cycle &) override
  {
    if (const auto * value = in.get()) {
      say("accept " + value->data + " " + std::to_string(in.refused()) + " " + std::to_string(in.info()->seq));
    }
  }
};

std::unique_ptr<Feature> make_topic() {return std::make_unique<Topic>();}
std::unique_ptr<Feature> make_drain() {return std::make_unique<Drain>();}
std::unique_ptr<Feature> make_service() {return std::make_unique<Service>();}
std::unique_ptr<Feature> make_action() {return std::make_unique<Action>();}
std::unique_ptr<Feature> make_parameter() {return std::make_unique<Parameter>();}
std::unique_ptr<Feature> make_rate_param() {return std::make_unique<RateParam>();}
std::unique_ptr<Feature> make_tf() {return std::make_unique<Tf>();}
std::unique_ptr<Feature> make_tf_view() {return std::make_unique<TfView>();}
std::unique_ptr<Feature> make_lifecycle() {return std::make_unique<Lifecycle>();}
std::unique_ptr<Feature> make_lifecycle_error() {return std::make_unique<LifecycleError>();}
std::unique_ptr<Feature> make_modes() {return std::make_unique<Modes>();}
std::unique_ptr<Feature> make_shared() {return std::make_unique<SharedState>();}
std::unique_ptr<Feature> make_trigger_data() {return std::make_unique<TriggerData>();}
std::unique_ptr<Feature> make_trigger_port() {return std::make_unique<TriggerPort>();}
std::unique_ptr<Feature> make_trigger_topic() {return std::make_unique<TriggerTopic>();}
std::unique_ptr<Feature> make_trigger_named() {return std::make_unique<TriggerNamed>();}
std::unique_ptr<Feature> make_trigger_request() {return std::make_unique<TriggerRequest>();}
std::unique_ptr<Feature> make_max_age() {return std::make_unique<MaxAge>();}
std::unique_ptr<Feature> make_valid_for() {return std::make_unique<ValidFor>();}
std::unique_ptr<Feature> make_integrity() {return std::make_unique<Integrity>();}
std::unique_ptr<Feature> make_acceptance() {return std::make_unique<Acceptance>();}

crom::State state_named(const std::string & name)
{
  return name == "inactive" ? crom::State::Inactive :
         name == "unconfigured" ? crom::State::Unconfigured : crom::State::Active;
}

// The report output, the feature's ports and its start; its code for the transitions when
// the component is not a class.
void make(Feature & f, crom::Component & cell, Context & ctx, bool code)
{
  f.ports(cell, ctx);
  crom::Options kept;
  kept.history = 64;
  f.out = cell.connect_out<String>("/m/out", kept);
  f.write(f.out);
  if (!f.start.empty()) {cell.start_in(state_named(f.start));}
  if (code) {cell.set_on_transition([&f](crom::Transition t) {return f.on_transition(t);});}
}

// The schedule of the step of the feature: its ports, and what wakes it besides the base.
crom::Schedule declared(Feature & f, crom::Schedule s)
{
  for (auto * list : {&f.pictured, &f.written, &f.data, &f.servers, &f.of_ports}) {
    for (auto & declare : *list) {declare(s);}
  }
  if (!f.topics_of.empty()) {s.on_topics(f.topics_of);}
  for (auto & trigger : f.on) {s.on(trigger);}
  if (f.rate) {s.hz_from(f.rate);}
  // What wakes it besides a slow clock wakes it at most 20 times a second.
  if (f.clock < 20.0) {s.at_most(20.0);}
  return s;
}

// Runs `run`; a feature that ends the run with an error says how, and in which state.
template<typename Run>
void running(Feature & f, crom::Component & cell, Run && run)
{
  try {
    run();
  } catch (const std::exception & e) {
    if (!f.ends_by_error) {throw;}
    std::cout << "END " << e.what() << std::endl;
    std::cout << "STATE " << crom::to_string(cell.state()) << std::endl;
  }
}

Context of_component(crom::Component & cell)
{
  return Context{[&cell](const std::string & name) {return cell.trigger(name);}};
}

void model_run(Feature & f)
{
  crom::Component cell("cell");
  auto ctx = of_component(cell);
  make(f, cell, ctx, true);
  f.before_run(cell);
  // What wakes the step besides its clock: its own inputs and servers.
  auto schedule = crom::hz(f.clock);
  for (auto * list : {&f.data, &f.servers}) {
    for (auto & declare : *list) {declare(schedule);}
  }
  if (f.clock < 20.0) {schedule.at_most(20.0);}
  running(f, cell, [&] {
      const auto report = cell.run(schedule, f.all, [&f](crom::Cycle & c) {f.step(c);});
      std::cout << "REPORT " << report << std::endl;
    });
}

// The class form (D-157, D-174): step() and on_transition() of the class.
class CellNode : public crom::Component
{
public:
  CellNode(Feature & f, bool tick)
  : crom::Component("cell"), f_(f)
  {
    auto ctx = of_component(*this);
    make(f, *this, ctx, false);
    if (tick) {
      tick_ = connect_in<String>("/m/tick");
      schedule(declared(f, crom::on_new_data(tick_)));
    } else {
      schedule(declared(f, crom::hz(f.clock)));
    }
  }
  void step(crom::Cycle & cycle) override {f_.step(cycle);}
  bool on_transition(crom::Transition t) override {return f_.on_transition(t);}

private:
  Feature & f_;
  crom::In<String> tick_;
};

void class_form(Feature & f, bool tick)
{
  CellNode cell(f, tick);
  f.before_run(cell);
  running(f, cell, [&] {
      const auto report = cell.run();
      std::cout << "REPORT " << report << std::endl;
    });
}

void model_schedule(Feature & f) {class_form(f, false);}
void model_on_data_calling(Feature & f) {class_form(f, true);}

void two_activities(Feature & f, bool calling, bool tick)
{
  crom::Component cell("cell");
  auto ctx = of_component(cell);
  make(f, cell, ctx, true);
  crom::In<String> tick_in;
  crom::Schedule base = crom::hz(f.clock);
  if (tick) {
    tick_in = cell.connect_in<String>("/m/tick");
    base = crom::on_new_data(tick_in);
  }
  auto work = declared(f, base);
  if (calling) {work.in_calling_thread();}
  cell.activity("work", work, [&f](crom::Cycle & c) {f.step(c);});
  auto beat = crom::hz(10.0);
  for (auto & declare : f.helper_written) {declare(beat);}
  for (auto & trigger : f.helper_raises) {beat.raises(trigger);}
  cell.activity("beat", beat, [&f](crom::Cycle & c) {f.helper(c);});
  f.before_run(cell);
  running(f, cell, [&] {
      const auto reports = crom::run(cell);
      std::cout << "REPORT " << reports << std::endl;
    });
}

void model_activity(Feature & f) {two_activities(f, false, false);}
void model_calling_thread(Feature & f) {two_activities(f, true, false);}
void model_on_data(Feature & f) {two_activities(f, false, true);}

void model_chain(Feature & f)
{
  crom::Component cell("cell");
  crom::Component head("head");
  const double rate = std::max(f.clock, 10.0);
  crom::Activity chain("line", crom::hz(rate));
  Context ctx{[&chain](const std::string & name) {return chain.trigger(name);}};
  make(f, cell, ctx, true);
  // A component of the run has its main cycles there: its steps in the chain have a name.
  auto & first = chain.add(head, f.helper_all, [&f](crom::Cycle & c) {f.helper(c);}).cycle("line");
  for (auto & trigger : f.helper_raises) {first.raises(trigger);}
  auto & stage = chain.add(cell, f.all, [&f](crom::Cycle & c) {f.step(c);}).cycle("line");
  if (!f.data.empty()) {stage.on_new_data();}
  for (auto & trigger : f.on) {stage.on(trigger);}
  std::vector<crom::TopicTrigger> data;
  if (!f.topics_of.empty()) {data.push_back(chain.trigger("data", f.topics_of));}
  if (!f.of_ports.empty()) {data.push_back(chain.trigger_on_ports("data", f.ports_of));}
  for (auto & trigger : data) {stage.on(trigger);}
  if (!f.servers.empty()) {stage.on_request();}
  if (f.rate) {
    stage.hz(f.rate);
  } else if (f.clock < rate) {
    stage.hz(f.clock);
  }
  f.before_run(cell);
  running(f, cell, [&] {
      const auto reports = crom::run(cell, head, chain);
      std::cout << "REPORT " << reports << std::endl;
    });
}

using Make = std::unique_ptr<Feature> (*)();
using Model = void (*)(Feature &);

}  // namespace

int main(int argc, char ** argv)
{
  if (argc != 3) {
    std::fprintf(stderr, "usage: matrix_cpp <feature> <model>\n");
    return 2;
  }
  // Every feature and model of matrix.yaml has its function here, or this does not build.
  const std::map<std::string, Make> features{
#define FEATURE(name) {#name, &make_ ## name},
    MATRIX_FEATURES(FEATURE)
#undef FEATURE
  };
  const std::map<std::string, Model> models{
#define MODEL(name) {#name, &model_ ## name},
    MATRIX_MODELS(MODEL)
#undef MODEL
  };
  crom::init(argc, argv);
  auto feature = features.at(argv[1])();
  models.at(argv[2])(*feature);
  return 0;
}
