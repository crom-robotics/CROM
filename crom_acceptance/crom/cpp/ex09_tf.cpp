#include <array>
#include <cmath>
#include <optional>

#include "crom/crom.hpp"

// 100 Hz: the robot goes round the origin of world.
class TfPublisher : public crom::Component
{
public:
  TfPublisher()
  : crom::Component("tf_publisher")
  {
    tf_ = tf_broadcaster();
    schedule(crom::hz(100.0));
  }

  void step(crom::Cycle & cycle) override
  {
    if (!start_) {
      start_ = cycle.now();
    }
    const double angle = 0.5 * (cycle.now() - *start_).seconds();
    tf_.send(
      "world", "robot", cycle.now(),
      crom::Transform::from_xy_yaw(2.0 * std::cos(angle), 2.0 * std::sin(angle), angle));
  }

private:
  crom::TfBroadcaster tf_;
  std::optional<crom::Time> start_;
};

// 1 Hz: where is the robot in world?
class TfReader : public crom::Component
{
public:
  TfReader()
  : crom::Component("tf_reader")
  {
    tf_ = tf();
    schedule(crom::hz(1.0));
  }

  void step(crom::Cycle &) override
  {
    if (const auto found = tf_.latest("world", "robot")) {
      const auto & p = found->transform.translation;
      // A point one metre ahead of the robot, in world: transform * point, as in tf2.
      const auto ahead = found->transform * std::array<double, 3>{1.0, 0.0, 0.0};
      info("robot at (%.2f, %.2f) in world, looking at (%.2f, %.2f)", p[0], p[1], ahead[0], ahead[1]);
    } else {
      info("Not yet: %s", tf_.why().c_str());  // a lookup never waits
    }
  }

private:
  crom::Tf tf_;
};

int main(int argc, char ** argv)
{
  crom::init(argc, argv);
  TfPublisher publisher;
  TfReader reader;
  crom::run(publisher, reader);
  return 0;
}
