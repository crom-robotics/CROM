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

// crom_dds_bridge: topics between ROS 2 over DDS and CROM.
//
//     RMW_IMPLEMENTATION=rmw_fastrtps_cpp crom_dds_bridge --to-crom /odom /tf --to-dds /cmd_vel
//
// Its DDS side is a node of rclcpp (crom_dds_bridge), its CROM side a component
// (dds_bridge); it runs as a cycle of CROM (`crom ps`), 200 times per second by default.

#include <cstdlib>
#include <iostream>
#include <memory>
#include <string>
#include <vector>

#include "crom_dds_bridge/bridge.hpp"

namespace
{

const char * const USAGE =
  "usage: crom_dds_bridge [--name N] [--rate HZ] --to-crom TOPIC... [--to-dds TOPIC...] [--ros-args ...]\n"
  "  --to-crom   topics that DDS publishers write, to CROM\n"
  "  --to-dds    topics that CROM writers write, to DDS subscribers\n"
  "  --name      the name of its CROM component (dds_bridge)\n"
  "  --rate      how many times per second it passes messages (200)\n"
  "Its DDS side is the RMW of the process (RMW_IMPLEMENTATION), never rmw_zenoh.\n";

struct Arguments
{
  std::string name{"dds_bridge"};
  double rate{200.0};
  std::vector<crom_dds_bridge::Route> routes;
};

// What is not ours (from --ros-args on) is left to rclcpp.
Arguments parse(int argc, char ** argv)
{
  Arguments args;
  const crom_dds_bridge::Direction * way = nullptr;
  static const crom_dds_bridge::Direction to_crom = crom_dds_bridge::Direction::ToCrom;
  static const crom_dds_bridge::Direction to_dds = crom_dds_bridge::Direction::ToDds;
  for (int i = 1; i < argc; ++i) {
    const std::string word = argv[i];
    if (word == "--ros-args") {
      break;
    } else if (word == "-h" || word == "--help") {
      std::cout << USAGE;
      std::exit(0);
    } else if (word == "--to-crom") {
      way = &to_crom;
    } else if (word == "--to-dds") {
      way = &to_dds;
    } else if (word == "--name" || word == "--rate") {
      if (i + 1 >= argc) {
        throw crom::Error(crom::Status::Argument, word + " needs a value");
      }
      const std::string value = argv[++i];
      if (word == "--name") {
        args.name = value;
      } else {
        char * end = nullptr;
        args.rate = std::strtod(value.c_str(), &end);
        if (end == value.c_str() || *end != '\0' || !(args.rate > 0.0)) {
          throw crom::Error(crom::Status::Argument, "--rate needs a positive number, not " + value);
        }
      }
      way = nullptr;
    } else if (!word.empty() && word[0] == '-') {
      throw crom::Error(crom::Status::Argument, "unknown option " + word);
    } else if (way == nullptr) {
      throw crom::Error(crom::Status::Argument,
          "which way does " + word + " go? (--to-crom or --to-dds before it)");
    } else {
      args.routes.push_back(crom_dds_bridge::Route{word, *way});
    }
  }
  return args;
}

}  // namespace

int main(int argc, char ** argv)
{
  Arguments args;
  try {
    args = parse(argc, argv);
  } catch (const crom::Error & error) {
    std::cerr << "crom_dds_bridge: " << error.what() << "\n" << USAGE;
    return 2;
  }
  // Asked before anything starts: over rmw_zenoh it would not even open a DDS side.
  if (!crom_dds_bridge::speaks_dds()) {
    std::cerr << "crom_dds_bridge: its DDS side runs on " << rmw_get_implementation_identifier() <<
      ": CROM already meets those nodes; run it with a DDS RMW (RMW_IMPLEMENTATION=rmw_fastrtps_cpp)\n";
    return 2;
  }
  // CROM takes Ctrl-C: it ends the cycle in order.
  rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
  int status = 0;
  try {
    auto node = std::make_shared<rclcpp::Node>("crom_dds_bridge");
    crom::Component component(args.name);
    crom_dds_bridge::Bridge bridge(node, component, args.routes);
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    component.info(
      std::string("bridging ") + std::to_string(args.routes.size()) + " topic(s) with DDS (" +
      rmw_get_implementation_identifier() + ")");
    component.run(crom::Schedule::hz(args.rate), crom::Inputs(), [&](crom::Cycle &) {
        bridge.step(executor);
                                                                                                           });
    for (const auto & c : bridge.counts()) {
      std::cout << c.topic << (c.direction ==
      crom_dds_bridge::Direction::ToCrom ? " to CROM: " : " to DDS: ") <<
        c.messages << " messages" <<
        (c.refused ? ", " + std::to_string(c.refused) + " refused" : "") << "\n";
    }
  } catch (const std::exception & error) {
    std::cerr << "crom_dds_bridge: " << error.what() << std::endl;
    status = 1;
  }
  rclcpp::shutdown();
  return status;
}
