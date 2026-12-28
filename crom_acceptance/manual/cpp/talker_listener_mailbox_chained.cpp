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


// fmrico's talker-listener_mailbox_chained.cpp: both steps in one chain, the message passed
// by a mailbox within the cycle.
#include <chrono>
#include <string>
#include "crom/crom.hpp"
#include "crom/std_msgs/msg/header.hpp"
#include "report.hpp"

using namespace std::chrono_literals;
using Header = crom::std_msgs::msg::Header;

class RTTalker : public crom::Component
{
public:
  RTTalker(const std::string & name, crom::Mailbox<Header> & mailbox)
  : crom::Component(name), pub_(mailbox.sender()) {}

  void produce_number(crom::Cycle &)
  {
    message_.stamp = now();
    pub_.send(message_);
  }

private:
  crom::MailboxSender<Header> pub_;
  Header message_;
};

class RTListener : public crom::Component
{
public:
  RTListener(const std::string & name, crom::Mailbox<Header> & mailbox)
  : crom::Component(name), sub_(mailbox.receiver()) {}

  void process_number(crom::Cycle &)
  {
    sub_.drain(
      [&](const Header & message) {
        const crom::Time stamp = message.stamp;
        info("received a message with delay %f ms", (now() - stamp).milliseconds());
      });
  }

private:
  crom::MailboxReceiver<Header> sub_;
};

int main(int argc, char ** argv)
{
  crom::init(argc, argv);
  crom::Mailbox<Header> mailbox_number("number", 8);
  RTTalker talker("rtalker", mailbox_number);
  RTListener listener("rlistener", mailbox_number);
  crom::Activity chain("estimate", crom::hz(5.0).realtime(crom::Realtime::IfPermitted).deadline(200ms).budget(150ms));
  chain.add(talker, &RTTalker::produce_number);
  chain.add(listener, &RTListener::process_number);
  print_reports(crom::run(chain));
  return 0;
}
