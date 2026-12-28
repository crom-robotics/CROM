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


// fmrico's talker-listener.cpp: the activity is made before its output is connected (D-179:
// the order does not matter), and the listener runs on each number as it comes.
#include <chrono>
#include <string>
#include "crom/crom.hpp"
#include "crom/std_msgs/msg/int32.hpp"
#include "report.hpp"

using namespace std::chrono_literals;

class RTTalker : public crom::Component
{
public:
  explicit RTTalker(const std::string & name)
  : crom::Component(name)
  {
    crom::Schedule my_schedule = crom::hz(5.0).realtime(crom::Realtime::IfPermitted).deadline(200ms).budget(150ms);
    activity(name + "_main", my_schedule.outputs(pub_), &RTTalker::step);
    pub_ = connect_out<crom::std_msgs::msg::Int32>("number");
  }

  void step(crom::Cycle & cycle)
  {
    auto span = cycle.span("step");
    pub_.set(crom::std_msgs::msg::Int32{count_++});
  }

private:
  int count_ = 0;
  crom::Out<crom::std_msgs::msg::Int32> pub_;
};

class RTListener : public crom::Component
{
public:
  explicit RTListener(const std::string & name)
  : crom::Component(name)
  {
    activity(name + "_main", crom::on_new_data(sub_).realtime(crom::Realtime::IfPermitted), &RTListener::process);
    sub_ = connect_in<crom::std_msgs::msg::Int32>("number");
  }

  void process(crom::Cycle & cycle)
  {
    auto span = cycle.span("process_number");
    int taken = 0;
    sub_.drain(
      [&](const crom::std_msgs::msg::Int32 & message, const crom::SampleInfo & sample_info) {
        const crom::Duration age = now() - sample_info.stamp;
        info("received %d with age %f ms", message.data, age.milliseconds());
        ++taken;
      });
    info("took %d", taken);
  }

private:
  crom::In<crom::std_msgs::msg::Int32> sub_;
};

int main(int argc, char ** argv)
{
  crom::init(argc, argv);
  RTTalker talker("rtalker");
  RTListener listener("rlistener");
  print_reports(crom::run(talker, listener));
  return 0;
}
