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

#ifndef CROM_DDS_BRIDGE__BRIDGE_HPP_
#define CROM_DDS_BRIDGE__BRIDGE_HPP_

// Topics between ROS 2 over DDS and CROM, in one process: for hardware whose driver speaks
// only DDS (the iRobot Create 3 base). The messages pass as CDR bytes: no code per type.
//
// To CROM, each DDS publisher becomes a writer of the CROM topic of its own, with the
// history and durability it has: /tf of several publishers loses none, and /tf_static
// keeps what each one said. To DDS, one publisher per topic sends what CROM writers write.
// The types come from the DDS graph; a topic waits until somebody there has it.

#include <rmw/rmw.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <cstdint>
#include <map>
#include <memory>
#include <mutex>
#include <set>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "crom/crom.hpp"
#include "rclcpp/rclcpp.hpp"

namespace crom_dds_bridge
{

/// Which way the messages of a topic go.
enum class Direction {ToCrom, ToDds};

/// One topic and its way. A topic goes one way only.
struct Route
{
  std::string topic;
  Direction direction;
};

/// What went through one topic.
struct Counts
{
  std::string topic;
  Direction direction;
  std::string type;
  std::uint64_t messages{0};
  std::uint64_t refused{0};
  std::size_t writers{0};
};

using Gid = std::array<std::uint8_t, RMW_GID_STORAGE_SIZE>;

/// The bridge: its DDS side is `node`, its CROM side is `component`. Call step() regularly
/// (in a CROM cycle): it takes what came from each side and gives it to the other.
class Bridge
{
public:
  Bridge(
    rclcpp::Node::SharedPtr node, crom::Component & component,
    const std::vector<Route> & routes)
  : node_(std::move(node)), component_(component)
  {
    std::set<std::string> seen;
    for (const auto & route : routes) {
      const std::string name = node_->get_node_topics_interface()->resolve_topic_name(route.topic);
      if (!seen.insert(name).second) {
        throw crom::Error(crom::Status::Argument,
            name + " is given twice: a topic goes one way only");
      }
      if (route.direction == Direction::ToCrom) {
        to_crom_[name].topic = name;
      } else {
        to_dds_[name].topic = name;
      }
    }
    if (seen.empty()) {
      throw crom::Error(crom::Status::Argument, "no topic to bridge");
    }
  }

  Bridge(const Bridge &) = delete;
  Bridge & operator=(const Bridge &) = delete;

  /// The threads that send to DDS stop, and are waited for.
  ~Bridge()
  {
    stop_ = true;
    for (auto & [name, link] : to_dds_) {
      if (link.forwarder.joinable()) {
        link.forwarder.join();
      }
    }
  }

  /// What the DDS side brought (its callbacks run in `executor`), after looking at the
  /// graph: for a program that spins by itself (the tests). The bridge spins with a timer.
  void step(rclcpp::Executor & executor)
  {
    discover();
    executor.spin_some(std::chrono::nanoseconds(0));
  }

  /// Looks at the DDS graph for topics that appeared or changed, once a second at most:
  /// a timer of the node calls it. What comes from DDS is written to CROM in its callback,
  /// and what CROM writers write is sent by a thread that sleeps until there is something:
  /// nothing runs while nothing comes (§18.0b).
  void discover()
  {
    const auto now = std::chrono::steady_clock::now();
    if (now < next_discovery_) {
      return;
    }
    next_discovery_ = now + std::chrono::seconds(1);
    for (auto & [name, link] : to_crom_) {
      discover_publishers(link);
    }
    for (auto & [name, link] : to_dds_) {
      discover_subscribers(link);
    }
  }

  /// What went through each topic, those to CROM first.
  std::vector<Counts> counts() const
  {
    std::vector<Counts> out;
    for (const auto & [name, link] : to_crom_) {
      out.push_back(Counts{name, Direction::ToCrom, link.type, link.messages, link.refused,
          link.writers.size()});
    }
    for (const auto & [name, link] : to_dds_) {
      out.push_back(Counts{name, Direction::ToDds, link.type, link.messages.load(), 0,
          link.publisher ? 1u : 0u});
    }
    return out;
  }

private:
  struct Writer
  {
    crom::GenericOut out;
    // Missing from the last look at the graph: gone if it is missing from the next too
    // (the graph of DDS lags behind its messages).
    bool missing{false};
    // The order of its last message among those of the topic.
    std::uint64_t heard{0};
  };

  struct ToCrom
  {
    std::string topic;
    std::string type;
    rclcpp::GenericSubscription::SharedPtr subscription;
    rclcpp::QoS qos{10};
    std::map<Gid, rclcpp::QoS> publishers;
    std::map<Gid, Writer> writers;
    std::uint64_t messages{0};
    std::uint64_t refused{0};
    std::uint64_t heard{0};
  };

  struct ToDds
  {
    std::string topic;
    std::string type;
    std::unique_ptr<crom::GenericIn> in;
    rclcpp::GenericPublisher::SharedPtr publisher;
    std::atomic<std::uint64_t> messages{0};
    // Sleeps on `in` and sends what comes; its own once both ends exist.
    std::thread forwarder;
  };

  // Publishers of DDS (not this bridge) and their QoS; the subscription that hears them all.
  void discover_publishers(ToCrom & link)
  {
    const auto infos = node_->get_publishers_info_by_topic(link.topic);
    std::map<Gid, rclcpp::QoS> found;
    std::string type;
    for (const auto & info : infos) {
      if (info.node_name() == node_->get_name() &&
        info.node_namespace() == node_->get_namespace())
      {
        continue;
      }
      if (type.empty()) {
        type = info.topic_type();
      } else if (info.topic_type() != type) {
        warn_once(link.topic + ": publishers of " + type + " and of " + info.topic_type() +
            "; only " + type + " passes");
        continue;
      }
      found.emplace(info.endpoint_gid(), info.qos_profile());
    }
    // Writers of publishers that are gone go with them: CROM readers see them leave. Some
    // RMW (CycloneDDS) name the publisher of a message otherwise than the graph does: those
    // writers are counted, not matched, and the ones silent longest go when they are more
    // than the publishers left.
    std::size_t matched = 0;
    std::vector<std::map<Gid, Writer>::iterator> unmatched;
    for (auto it = link.writers.begin(); it != link.writers.end(); ++it) {
      if (found.count(it->first)) {
        it->second.missing = false;
        ++matched;
      } else {
        unmatched.push_back(it);
      }
    }
    std::sort(unmatched.begin(), unmatched.end(),
      [](const auto & a, const auto & b) {return a->second.heard > b->second.heard;});
    const std::size_t room = found.size() - matched;
    for (std::size_t i = 0; i < unmatched.size(); ++i) {
      auto & writer = unmatched[i]->second;
      if (i < room) {
        writer.missing = false;
      } else if (!writer.missing) {
        writer.missing = true;
      } else {
        link.writers.erase(unmatched[i]);
      }
    }
    link.publishers = found;
    if (found.empty()) {
      return;
    }
    if (link.type.empty()) {
      link.type = type;
    } else if (link.type != type) {
      warn_once(link.topic + " changed type from " + link.type + " to " + type + "; it keeps " +
          link.type);
      return;
    }
    // Best effort if any is (a reliable reader would not hear it); transient local only if
    // all are (one volatile publisher would not match); the deepest history.
    bool best_effort = false;
    bool all_transient = true;
    std::size_t depth = 1;
    for (const auto & [gid, qos] : found) {
      const auto profile = qos.get_rmw_qos_profile();
      best_effort = best_effort || profile.reliability == RMW_QOS_POLICY_RELIABILITY_BEST_EFFORT;
      all_transient = all_transient &&
        profile.durability == RMW_QOS_POLICY_DURABILITY_TRANSIENT_LOCAL;
      depth = std::max<std::size_t>(depth, profile.depth);
    }
    rclcpp::QoS qos(rclcpp::KeepLast(std::max<std::size_t>(depth, 10)));
    best_effort ? qos.best_effort() : qos.reliable();
    all_transient ? qos.transient_local() : qos.durability_volatile();
    if (link.subscription && qos == link.qos) {
      return;
    }
    link.qos = qos;
    ToCrom * target = &link;
    link.subscription = node_->create_generic_subscription(
      link.topic, link.type, qos,
      [this, target](std::shared_ptr<const rclcpp::SerializedMessage> message,
      const rclcpp::MessageInfo & info) {
        to_crom(*target, *message, info);
      });
    component_.info(
      link.topic + " (" + link.type + "): DDS to CROM, " + std::to_string(found.size()) +
        " publisher(s), " +
      (best_effort ? "best effort" : "reliable") + (all_transient ? ", transient local" : ""));
  }

  // A message of DDS: to the CROM writer of its publisher, made the first time.
  void to_crom(
    ToCrom & link, const rclcpp::SerializedMessage & message,
    const rclcpp::MessageInfo & info)
  {
    Gid gid{};
    const auto & publisher = info.get_rmw_message_info().publisher_gid;
    std::copy(publisher.data, publisher.data + RMW_GID_STORAGE_SIZE, gid.begin());
    auto it = link.writers.find(gid);
    if (it == link.writers.end()) {
      crom::Options options;
      // The QoS of its publisher; that of the subscription when the graph names it otherwise.
      const auto qos = link.publishers.find(gid);
      const auto profile =
        (qos != link.publishers.end() ? qos->second : link.qos).get_rmw_qos_profile();
      options.reliable = profile.reliability != RMW_QOS_POLICY_RELIABILITY_BEST_EFFORT;
      options.transient_local = profile.durability == RMW_QOS_POLICY_DURABILITY_TRANSIENT_LOCAL;
      // Keep all (depth 0) is kept as the deepest history CROM keeps here.
      const std::size_t depth = profile.depth == 0 ? 64 : std::min<std::size_t>(profile.depth, 64);
      options.depth = static_cast<std::uint32_t>(depth);
      // What a reader that drains the topic must not miss: the history of the publisher.
      options.history = static_cast<std::uint32_t>(depth - 1);
      it = link.writers.emplace(gid,
          Writer{component_.connect_out_generic(link.topic, link.type, options)}).first;
    }
    it->second.heard = ++link.heard;
    const auto & raw = message.get_rcl_serialized_message();
    try {
      // Its stamps to this machine's clock when the publisher's machine has another (D-197)
      const auto said = it->second.out.set_from_outside(raw.buffer, raw.buffer_length,
          gid.data(), info.get_rmw_message_info().source_timestamp);
      if (!said.empty()) {
        component_.warn(said.substr(0, said.size() - 1));
      }
      ++link.messages;
    } catch (const crom::Error & error) {
      ++link.refused;
      warn_once(link.topic + ": " + error.what());
    }
  }

  // Subscribers of DDS say the type; then CROM is read and a DDS publisher sends it.
  void discover_subscribers(ToDds & link)
  {
    if (link.publisher) {
      return;
    }
    const auto infos = node_->get_subscriptions_info_by_topic(link.topic);
    bool transient = false;
    std::string type;
    for (const auto & info : infos) {
      if (info.node_name() == node_->get_name() &&
        info.node_namespace() == node_->get_namespace())
      {
        continue;
      }
      type = type.empty() ? info.topic_type() : type;
      transient = transient ||
        info.qos_profile().get_rmw_qos_profile().durability ==
        RMW_QOS_POLICY_DURABILITY_TRANSIENT_LOCAL;
    }
    if (type.empty()) {
      return;
    }
    link.type = type;
    // Reliable matches every reader; transient local if a reader wants what came before.
    rclcpp::QoS qos(rclcpp::KeepLast(10));
    qos.reliable();
    transient ? qos.transient_local() : qos.durability_volatile();
    link.in = std::make_unique<crom::GenericIn>(component_.connect_in_generic(link.topic, type));
    link.publisher = node_->create_generic_publisher(link.topic, type, qos);
    ToDds * forwarded = &link;
    link.forwarder = std::thread([this, forwarded] {forward(*forwarded);});
    component_.info(link.topic + " (" + type + "): CROM to DDS");
  }

  // Sends to DDS what CROM writers write, as it comes: it sleeps on the topic (a futex)
  // and wakes when a writer publishes, or now and then to see whether to stop.
  void forward(ToDds & link)
  {
    while (!stop_) {
      try {
        if (!link.in->wait(std::chrono::milliseconds(500))) {
          continue;
        }
        link.in->drain([&](const std::uint8_t * data, std::size_t size, const crom::SampleInfo &) {
            rclcpp::SerializedMessage message(size);
            auto & raw = message.get_rcl_serialized_message();
            std::copy(data, data + size, raw.buffer);
            raw.buffer_length = size;
            link.publisher->publish(message);
            ++link.messages;
          });
      } catch (const std::exception & error) {
        warn_once(link.topic + ": " + error.what());
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
      }
    }
  }

  void warn_once(const std::string & text)
  {
    // The thread of DDS and those that send to it warn too.
    std::lock_guard<std::mutex> lock(warn_mutex_);
    if (warned_.insert(text).second) {
      component_.warn(text);
    }
  }

  rclcpp::Node::SharedPtr node_;
  crom::Component & component_;
  std::map<std::string, ToCrom> to_crom_;
  std::map<std::string, ToDds> to_dds_;
  std::set<std::string> warned_;
  std::mutex warn_mutex_;
  std::chrono::steady_clock::time_point next_discovery_{};
  std::atomic<bool> stop_{false};
};

/// Whether this process speaks DDS: with rmw_zenoh there is nothing to bridge, CROM already
/// meets those nodes, and bridging would send every message round.
inline bool speaks_dds()
{
  const std::string rmw = rmw_get_implementation_identifier();
  return rmw.find("zenoh") == std::string::npos;
}

}  // namespace crom_dds_bridge

#endif  // CROM_DDS_BRIDGE__BRIDGE_HPP_
