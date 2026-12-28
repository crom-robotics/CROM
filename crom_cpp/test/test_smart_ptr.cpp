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

// Smart pointer names of the classes, as rclcpp gives them: SharedPtr, make_shared()...

#include <unistd.h>

#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <functional>
#include <memory>
#include <string>
#include <thread>
#include <type_traits>
#include <utility>
#include <vector>

#include "gtest/gtest.h"

#include "crom/crom.hpp"
#include "crom/macros.hpp"
#include "crom/example_interfaces/action/fibonacci.hpp"
#include "crom/example_interfaces/srv/add_two_ints.hpp"
#include "crom/std_msgs/msg/string.hpp"

using namespace std::chrono_literals;
using crom::example_interfaces::action::Fibonacci;
using crom::example_interfaces::srv::AddTwoInts;
using crom::std_msgs::msg::String;

namespace
{

// A private domain directory per test, removed at the end.
class Domain
{
public:
  Domain()
  {
    static std::atomic<int> next{0};
    dir_ = "/dev/shm/crom-cpp-ptr-test-" + std::to_string(getpid()) + "-" + std::to_string(next++);
    std::filesystem::remove_all(dir_);
  }
  ~Domain() {std::filesystem::remove_all(dir_);}

  const std::string & dir() const {return dir_;}

  // Shared memory slots left in the directory.
  std::size_t slots() const
  {
    std::size_t n = 0;
    if (std::filesystem::exists(dir_)) {
      for (const auto & entry : std::filesystem::directory_iterator(dir_)) {
        // Every component has its /rosout (D-179): what is counted is what the test made.
        const auto file = entry.path().filename().string();
        n += entry.path().extension() == ".data" && file.rfind("%2Frosout", 0) != 0;
      }
    }
    return n;
  }

private:
  std::string dir_;
};

String text(const std::string & data)
{
  String message;
  message.data = data;
  return message;
}

crom::Status status_of(const std::function<void()> & body)
{
  try {
    body();
  } catch (const crom::Error & e) {
    EXPECT_STRNE(e.what(), "");
    return e.status();
  }
  return static_cast<crom::Status>(0);
}

// Which names a class has.
template<typename T, typename = void>
struct HasShared : std::false_type {};
template<typename T>
struct HasShared<T, std::void_t<typename T::SharedPtr, typename T::ConstSharedPtr>>: std::true_type {};

template<typename T, typename = void>
struct HasWeak : std::false_type {};
template<typename T>
struct HasWeak<T, std::void_t<typename T::WeakPtr, typename T::ConstWeakPtr>>: std::true_type {};

template<typename T, typename = void>
struct HasUnique : std::false_type {};
template<typename T>
struct HasUnique<T, std::void_t<typename T::UniquePtr>>: std::true_type {};

template<typename T, typename = void>
struct HasMakeShared : std::false_type {};
template<typename T>
struct HasMakeShared<T, std::void_t<decltype(T::make_shared())>>: std::true_type {};

template<typename T, typename = void>
struct HasMakeUnique : std::false_type {};
template<typename T>
struct HasMakeUnique<T, std::void_t<decltype(T::make_unique())>>: std::true_type {};

// Whether make_shared() / make_unique() take these arguments.
template<typename Void, typename T, typename ... A>
struct CanMakeShared : std::false_type {};
template<typename T, typename ... A>
struct CanMakeShared<std::void_t<decltype(T::make_shared(std::declval<A>()...))>, T, A...>: std::true_type {};
template<typename T, typename ... A>
constexpr bool can_make_shared = CanMakeShared<void, T, A...>::value;

template<typename Void, typename T, typename ... A>
struct CanMakeUnique : std::false_type {};
template<typename T, typename ... A>
struct CanMakeUnique<std::void_t<decltype(T::make_unique(std::declval<A>()...))>, T, A...>: std::true_type {};
template<typename T, typename ... A>
constexpr bool can_make_unique = CanMakeUnique<void, T, A...>::value;

// Every name, each the pointer it should be.
template<typename T>
constexpr bool all_aliases()
{
  return std::is_same_v<typename T::SharedPtr, std::shared_ptr<T>>&&
         std::is_same_v<typename T::ConstSharedPtr, std::shared_ptr<const T>>&&
         std::is_same_v<typename T::WeakPtr, std::weak_ptr<T>>&&
         std::is_same_v<typename T::ConstWeakPtr, std::weak_ptr<const T>>&&
         std::is_same_v<typename T::UniquePtr, std::unique_ptr<T>>;
}

// make_shared() and make_unique() of a class made from a moved object of it.
template<typename T>
constexpr bool makers_from_moved()
{
  return std::is_same_v<decltype(T::make_shared(std::declval<T &&>())), std::shared_ptr<T>>&&
         std::is_same_v<decltype(T::make_unique(std::declval<T &&>())), std::unique_ptr<T>>;
}

// Classes of the user, with each macro.
struct Everything
{
  CROM_SMART_PTR_DEFINITIONS(Everything)
  int value = 7;
};

struct OnlyShared
{
  CROM_SHARED_PTR_DEFINITIONS(OnlyShared)
};

struct OnlyWeak
{
  CROM_WEAK_PTR_DEFINITIONS(OnlyWeak)
};

struct OnlyUnique
{
  CROM_UNIQUE_PTR_DEFINITIONS(OnlyUnique)
};

struct SharedNames
{
  CROM_SHARED_PTR_ALIASES(SharedNames)
};

struct WeakNames
{
  CROM_WEAK_PTR_ALIASES(WeakNames)
};

struct UniqueNames
{
  CROM_UNIQUE_PTR_ALIASES(UniqueNames)
};

struct Abstract
{
  CROM_SMART_PTR_ALIASES_ONLY(Abstract)
  virtual ~Abstract() = default;
  virtual int value() const = 0;
};

struct Concrete : Abstract
{
  CROM_SMART_PTR_DEFINITIONS(Concrete)
  int value() const override {return 3;}
};

template<typename T>
struct Box
{
  CROM_SMART_PTR_DEFINITIONS(Box<T>)
  explicit Box(T held)
  : value(std::move(held)) {}
  T value;
};

// Arguments reach the constructor as they were given: references stay references, and
// what is moved is moved.
struct Forwarded
{
  CROM_SMART_PTR_DEFINITIONS(Forwarded)
  Forwarded(int & counter, std::unique_ptr<int> owned, const std::string & name)
  : counter(counter), owned(std::move(owned)), name(name) {++counter;}
  int & counter;
  std::unique_ptr<int> owned;
  std::string name;
};

// A component of the user, as a node of rclcpp: with the macro, its make_shared() makes it.
class Planner : public crom::Component
{
public:
  CROM_SMART_PTR_DEFINITIONS(Planner)

  explicit Planner(const std::string & dir)
  : crom::Component("planner", "/nav", 6, dir), plan_(connect_out<String>("plan")) {}

  void publish(const std::string & data) {plan_.set(text(data));}

private:
  crom::Out<String> plan_;
};

// Without the macro, the names and makers are those of Component.
class Unnamed : public crom::Component
{
public:
  using crom::Component::Component;
};

}  // namespace

// The names, for every class of the API that has them.
static_assert(all_aliases<crom::Component>());
static_assert(all_aliases<crom::Sequence>());
static_assert(all_aliases<crom::Rate>());
static_assert(all_aliases<crom::Throttle>());
static_assert(all_aliases<crom::Tf>());
static_assert(all_aliases<crom::TfBroadcaster>());
static_assert(all_aliases<crom::In<String>>());
static_assert(all_aliases<crom::Out<String>>());
static_assert(all_aliases<crom::Param<double>>());
static_assert(all_aliases<crom::Param<std::vector<std::string>>>());
static_assert(all_aliases<crom::Server<AddTwoInts>>());
static_assert(all_aliases<crom::Client<AddTwoInts>>());
static_assert(all_aliases<crom::ActionServer<Fibonacci>>());
static_assert(all_aliases<crom::ActionClient<Fibonacci>>());

// What a component gives is made shared or unique from itself, moved; a component itself
// stays where it was made (D-179).
static_assert(makers_from_moved<crom::Tf>());
static_assert(makers_from_moved<crom::TfBroadcaster>());
static_assert(makers_from_moved<crom::In<String>>());
static_assert(makers_from_moved<crom::Out<String>>());
static_assert(makers_from_moved<crom::Param<double>>());
static_assert(makers_from_moved<crom::Server<AddTwoInts>>());
static_assert(makers_from_moved<crom::Client<AddTwoInts>>());
static_assert(makers_from_moved<crom::ActionServer<Fibonacci>>());
static_assert(makers_from_moved<crom::ActionClient<Fibonacci>>());
// And from nothing too: declared empty, connected later (D-160).
static_assert(HasMakeShared<crom::Tf>::value);
static_assert(HasMakeUnique<crom::Out<String>>::value);
// A sequence is made from nothing.
static_assert(HasMakeShared<crom::Sequence>::value && HasMakeUnique<crom::Sequence>::value);

// Makers exist for the arguments of a public constructor, and for no others.
static_assert(can_make_shared<crom::Component, std::string>);
static_assert(can_make_shared<crom::Component, const char *, const char *>);
static_assert(can_make_shared<crom::Component, std::string, std::string, std::uint32_t, std::string>);
static_assert(can_make_unique<crom::Component, std::string, std::string, std::vector<std::string>>);
// A component stays where it was made (D-179): not moved, so not made from another.
static_assert(!can_make_shared<crom::Component, crom::Component &&>);
static_assert(!std::is_move_constructible_v<crom::Component> && !std::is_move_assignable_v<crom::Component>);
static_assert(!can_make_shared<crom::Component>);
static_assert(!can_make_shared<crom::Component, int>);
static_assert(!can_make_unique<crom::Component, std::string, std::string, std::string, std::string, std::string>);
// Not copyable, so not made from a copy.
static_assert(!can_make_shared<crom::Component, const crom::Component &>);
static_assert(!can_make_unique<crom::Out<String>, crom::Out<String> &>);
static_assert(can_make_shared<crom::Rate, double> && can_make_unique<crom::Rate, std::chrono::milliseconds>);
static_assert(!can_make_shared<crom::Rate, std::string>);
static_assert(can_make_shared<crom::Throttle, std::chrono::seconds> && !can_make_shared<crom::Throttle>);
static_assert(can_make_shared<Forwarded, int &, std::unique_ptr<int>, const char *>);
// A reference to an int cannot bind to a temporary, nor a moved-only value be copied.
static_assert(!can_make_shared<Forwarded, int, std::unique_ptr<int>, const char *>);
static_assert(!can_make_unique<Forwarded, int &, const std::unique_ptr<int> &, const char *>);

// Each macro gives its names and no other.
static_assert(all_aliases<Everything>());
static_assert(HasMakeShared<Everything>::value && HasMakeUnique<Everything>::value);
static_assert(HasShared<OnlyShared>::value && HasMakeShared<OnlyShared>::value);
static_assert(!HasWeak<OnlyShared>::value && !HasUnique<OnlyShared>::value && !HasMakeUnique<OnlyShared>::value);
static_assert(HasWeak<OnlyWeak>::value);
static_assert(!HasShared<OnlyWeak>::value && !HasUnique<OnlyWeak>::value && !HasMakeShared<OnlyWeak>::value);
static_assert(HasUnique<OnlyUnique>::value && HasMakeUnique<OnlyUnique>::value);
static_assert(!HasShared<OnlyUnique>::value && !HasWeak<OnlyUnique>::value && !HasMakeShared<OnlyUnique>::value);
static_assert(HasShared<SharedNames>::value && !HasMakeShared<SharedNames>::value && !HasWeak<SharedNames>::value);
static_assert(HasWeak<WeakNames>::value && !HasShared<WeakNames>::value);
static_assert(HasUnique<UniqueNames>::value && !HasMakeUnique<UniqueNames>::value && !HasShared<UniqueNames>::value);
static_assert(all_aliases<Abstract>());
static_assert(!HasMakeShared<Abstract>::value && !HasMakeUnique<Abstract>::value);
static_assert(all_aliases<Box<int>>() && all_aliases<Box<std::string>>());
static_assert(!std::is_same_v<Box<int>::SharedPtr, Box<long>::SharedPtr>);

// A derived component with the macro has its own; without it, those of Component.
static_assert(all_aliases<Planner>());
static_assert(std::is_same_v<decltype(Planner::make_shared(std::string())), std::shared_ptr<Planner>>);
static_assert(std::is_same_v<decltype(Planner::make_unique(std::string())), std::unique_ptr<Planner>>);
static_assert(std::is_convertible_v<Planner::SharedPtr, crom::Component::SharedPtr>);
static_assert(std::is_convertible_v<Planner::UniquePtr, crom::Component::UniquePtr>);
static_assert(std::is_same_v<Unnamed::SharedPtr, std::shared_ptr<crom::Component>>);
static_assert(
  std::is_same_v<decltype(Unnamed::make_shared(std::string())), std::shared_ptr<crom::Component>>);

TEST(SmartPtr, macros_of_a_class_of_the_user)
{
  auto shared = Everything::make_shared();
  ASSERT_NE(shared, nullptr);
  EXPECT_EQ(shared->value, 7);
  Everything::ConstSharedPtr read_only = shared;
  EXPECT_EQ(read_only->value, 7);
  Everything::WeakPtr weak = shared;
  Everything::ConstWeakPtr const_weak = shared;
  EXPECT_EQ(weak.lock(), shared);
  shared->value = 8;
  EXPECT_EQ(const_weak.lock()->value, 8);
  shared.reset();
  read_only.reset();
  EXPECT_TRUE(weak.expired());
  EXPECT_TRUE(const_weak.expired());

  auto unique = Everything::make_unique();
  ASSERT_NE(unique, nullptr);
  Everything::SharedPtr from_unique = std::move(unique);
  EXPECT_EQ(unique, nullptr);
  EXPECT_EQ(from_unique->value, 7);

  EXPECT_NE(OnlyShared::make_shared(), nullptr);
  EXPECT_NE(OnlyUnique::make_unique(), nullptr);

  // Through the base, an abstract class with names only.
  Abstract::SharedPtr base = Concrete::make_shared();
  EXPECT_EQ(base->value(), 3);
  Abstract::UniquePtr owned = Concrete::make_unique();
  EXPECT_EQ(owned->value(), 3);

  // A template.
  EXPECT_EQ(Box<std::string>::make_shared("text")->value, "text");
  EXPECT_EQ(Box<int>::make_unique(42)->value, 42);
}

TEST(SmartPtr, arguments_reach_the_constructor_as_given)
{
  int counter = 0;
  const std::string name = "forwarded";
  auto shared = Forwarded::make_shared(counter, std::make_unique<int>(5), name);
  EXPECT_EQ(counter, 1);
  // The same int, not a copy of it.
  EXPECT_EQ(&shared->counter, &counter);
  ASSERT_NE(shared->owned, nullptr);
  EXPECT_EQ(*shared->owned, 5);
  EXPECT_EQ(shared->name, name);

  auto owned = std::make_unique<int>(9);
  auto unique = Forwarded::make_unique(counter, std::move(owned), "other");
  EXPECT_EQ(counter, 2);
  EXPECT_EQ(owned, nullptr);
  EXPECT_EQ(*unique->owned, 9);
  EXPECT_EQ(unique->name, "other");
}

TEST(SmartPtr, a_component_made_shared_or_unique_with_every_constructor)
{
  Domain domain;
  // In a domain given.
  auto shared = crom::Component::make_shared("shared", "/ns", 6, domain.dir());
  EXPECT_EQ(shared->name(), "shared");
  EXPECT_EQ(shared->node_namespace(), "/ns");
  auto unique = crom::Component::make_unique("unique", "/", 6, domain.dir());
  EXPECT_EQ(unique->name(), "unique");
  // Read-only access through a const pointer.
  crom::Component::ConstSharedPtr read_only = shared;
  EXPECT_EQ(read_only->name(), "shared");

  // In the domain of the environment, by name only and with arguments of its own.
  setenv("CROM_SHM_DIR", domain.dir().c_str(), 1);
  setenv("ROS_DOMAIN_ID", "6", 1);
  setenv("CROM_AUTOSTART", "0", 1);
  {
    auto by_name = crom::Component::make_shared("by_name");
    EXPECT_EQ(by_name->name(), "by_name");
    EXPECT_EQ(by_name->node_namespace(), "/");
    auto in_namespace = crom::Component::make_unique("in_namespace", "/robot");
    EXPECT_EQ(in_namespace->node_namespace(), "/robot");
    auto with_arguments = crom::Component::make_shared(
      "with_arguments", "/", std::vector<std::string>{"prog", "--ros-args", "-p", "speed:=0.5"});
    EXPECT_EQ(with_arguments->param("speed", 1.0).get(), 0.5);
    // The same writer and reader through both makers, in one domain.
    auto out = by_name->connect_out<String>("/chatter");
    auto input = in_namespace->connect_in<String>("/chatter");
    out.set(text("hello"));
    ASSERT_NE(input.get(), nullptr);
    EXPECT_EQ(input.get()->data, "hello");
  }
  unsetenv("CROM_SHM_DIR");
  unsetenv("ROS_DOMAIN_ID");
  unsetenv("CROM_AUTOSTART");
}

TEST(SmartPtr, a_failure_while_making_is_the_exception_of_the_constructor)
{
  Domain domain;
  EXPECT_EQ(
    status_of([&] {crom::Component::make_shared("bad name", "/", 6, domain.dir());}), crom::Status::Name);
  EXPECT_EQ(
    status_of([&] {crom::Component::make_unique("fine", "no_slash", 6, domain.dir());}), crom::Status::Name);
  EXPECT_EQ(status_of([] {crom::Rate::make_shared(0.0);}), crom::Status::Argument);
  EXPECT_EQ(status_of([] {crom::Rate::make_unique(-1ms);}), crom::Status::Argument);
  // Nothing is left behind, and the name is free.
  auto component = crom::Component::make_shared("fine", "/", 6, domain.dir());
  EXPECT_EQ(component->name(), "fine");
}

TEST(SmartPtr, what_a_component_gives_shared_outlives_the_pointer_to_it)
{
  Domain domain;
  auto writer = crom::Component::make_shared("writer", "/", 6, domain.dir());
  auto reader = crom::Component::make_unique("reader", "/", 6, domain.dir());
  auto out = crom::Out<String>::make_shared(writer->connect_out<String>("/chatter"));
  auto input = crom::In<String>::make_unique(reader->connect_in<String>("/chatter"));
  EXPECT_EQ(domain.slots(), 1u);

  crom::Component::WeakPtr weak = writer;
  // Several owners of the same output.
  crom::Out<String>::SharedPtr second_owner = out;
  crom::Out<String>::ConstSharedPtr observer = out;
  EXPECT_EQ(observer->topic(), "/chatter");
  EXPECT_EQ(observer->readers(), 1u);

  // The component goes; what it gave stays and works.
  writer.reset();
  EXPECT_TRUE(weak.expired());
  EXPECT_EQ(out->set(text("still here")), 1u);
  ASSERT_NE(input->get(), nullptr);
  EXPECT_EQ(input->get()->data, "still here");

  // The output lives while one owner has it.
  out.reset();
  observer.reset();
  EXPECT_EQ(domain.slots(), 1u);
  EXPECT_EQ(second_owner->set(text("last")), 2u);
  EXPECT_EQ(input->get()->data, "last");
  // Gone with its last owner; what it wrote outlives it, as with any writer.
  second_owner.reset();
  ASSERT_NE(input->get(), nullptr);
  EXPECT_EQ(input->get()->data, "last");
}

TEST(SmartPtr, parameters_transforms_and_timing_through_pointers)
{
  Domain domain;
  auto teller = crom::Component::make_shared("teller", "/", 6, domain.dir());
  auto asker = crom::Component::make_shared("asker", "/", 6, domain.dir());

  auto speed = crom::Param<double>::make_shared(teller->param("speed", 1.5));
  EXPECT_EQ(speed->get(), 1.5);
  auto names = crom::Param<std::vector<std::string>>::make_unique(
    teller->param("names", std::vector<std::string>{"a", "b"}));
  EXPECT_EQ(names->get(), (std::vector<std::string>{"a", "b"}));

  auto told = crom::TfBroadcaster::make_shared(teller->tf_broadcaster());
  auto tf = crom::Tf::make_unique(asker->tf());
  told->send_static("base", "laser", crom::Transform::from_translation(0.5, 0.0, 0.0));
  tf->update();
  const auto found = tf->at("base", "laser", crom::Time());
  ASSERT_TRUE(found) << tf->why();
  EXPECT_NEAR(found->transform.translation[0], 0.5, 1e-9);

  auto throttle = crom::Throttle::make_shared(1h);
  EXPECT_TRUE((*throttle)());
  EXPECT_FALSE((*throttle)());
  auto rate = crom::Rate::make_unique(1ms);
  EXPECT_EQ(rate->period(), 1ms);
  auto by_hz = crom::Rate::make_shared(100.0);
  EXPECT_EQ(by_hz->period(), 10ms);
}

TEST(SmartPtr, a_service_through_pointers)
{
  Domain domain;
  auto node = crom::Component::make_shared("node", "/", 6, domain.dir());
  auto client = crom::Client<AddTwoInts>::make_shared(node->client<AddTwoInts>("/add"));

  std::atomic<bool> stop{false};
  std::thread worker([&] {
      auto other = crom::Component::make_unique("server", "/", 6, domain.dir());
      auto server = crom::Server<AddTwoInts>::make_unique(other->serve<AddTwoInts>("/add"));
      while (!stop) {
        server->serve(
          [](const AddTwoInts::Request & request) {
            AddTwoInts::Response response;
            response.sum = request.a + request.b;
            return response;
          });
        std::this_thread::sleep_for(1ms);
      }
    });
  for (std::int64_t n = 0; n < 5; ++n) {
    AddTwoInts::Request request;
    request.a = n;
    request.b = 100;
    EXPECT_EQ(client->ask(request, 20s).sum, n + 100);
  }
  stop = true;
  worker.join();
}

TEST(SmartPtr, components_held_by_pointer_run_in_a_shared_sequence)
{
  Domain domain;
  auto sensor = crom::Component::make_shared("sensor", "/", 6, domain.dir());
  auto control = crom::Component::make_unique("control", "/", 6, domain.dir());
  auto raw = sensor->connect_out<String>("/raw");
  auto raw_in = control->connect_in<String>("/raw");
  std::vector<std::string> seen;

  auto sequence = crom::Sequence::make_shared();
  sequence->add(*sensor, crom::Inputs(), [&](crom::Cycle & cycle) {
      raw.set(text(std::to_string(cycle.number())));
    });
  sequence->add(*control, crom::Inputs(raw_in), [&](crom::Cycle & cycle) {
      seen.push_back(raw_in.get()->data);
      if (cycle.number() == 3) {
        cycle.stop();
      }
    });
  crom::Sequence::WeakPtr weak = sequence;
  const auto report = weak.lock()->run(crom::Schedule::every(2ms).handle_signals(false));
  EXPECT_EQ(report.whole.steps, 3u);
  EXPECT_EQ(seen, (std::vector<std::string>{"1", "2", "3"}));
}

TEST(SmartPtr, a_component_of_the_user_with_its_own_names)
{
  Domain domain;
  auto observer = crom::Component::make_shared("observer", "/", 6, domain.dir());
  auto plan = observer->connect_in<String>("/nav/plan");

  auto planner = Planner::make_shared(domain.dir());
  EXPECT_EQ(planner->name(), "planner");
  EXPECT_EQ(planner->node_namespace(), "/nav");
  planner->publish("go");
  ASSERT_NE(plan.get(), nullptr);
  EXPECT_EQ(plan.get()->data, "go");

  // As a component, wherever one is expected.
  crom::Component::SharedPtr as_component = planner;
  EXPECT_EQ(as_component->name(), "planner");
  Planner::WeakPtr weak = planner;
  planner.reset();
  EXPECT_FALSE(weak.expired());
  as_component.reset();
  EXPECT_TRUE(weak.expired());

  // Unique, and handed over to a shared owner.
  Planner::UniquePtr unique = Planner::make_unique(domain.dir());
  Planner::SharedPtr shared = std::move(unique);
  shared->publish("again");
  EXPECT_EQ(plan.get()->data, "again");

  // Without the macro, make_shared() makes a plain component.
  auto plain = Unnamed::make_shared("plain", "/", 6, domain.dir());
  EXPECT_EQ(plain->name(), "plain");
}
