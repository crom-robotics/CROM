#include <chrono>
#include <cmath>
#include <functional>
#include <memory>

#include "geometry_msgs/msg/point_stamped.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2/LinearMath/Quaternion.hpp"
#include "tf2/exceptions.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/buffer.hpp"
#include "tf2_ros/transform_broadcaster.hpp"
#include "tf2_ros/transform_listener.hpp"

using namespace std::chrono_literals;

// 100 Hz: the robot goes round the origin of world.
class TfPublisher : public rclcpp::Node
{
public:
  TfPublisher()
  : Node("tf_publisher")
  {
    broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    start_ = now();
    timer_ = create_wall_timer(10ms, std::bind(&TfPublisher::publish, this));
  }

private:
  void publish()
  {
    const auto stamp = now();
    const double angle = 0.5 * (stamp - start_).seconds();
    geometry_msgs::msg::TransformStamped t;
    t.header.stamp = stamp;
    t.header.frame_id = "world";
    t.child_frame_id = "robot";
    t.transform.translation.x = 2.0 * std::cos(angle);
    t.transform.translation.y = 2.0 * std::sin(angle);
    tf2::Quaternion q;
    q.setRPY(0.0, 0.0, angle);
    t.transform.rotation.x = q.x();
    t.transform.rotation.y = q.y();
    t.transform.rotation.z = q.z();
    t.transform.rotation.w = q.w();
    broadcaster_->sendTransform(t);
  }

  std::unique_ptr<tf2_ros::TransformBroadcaster> broadcaster_;
  rclcpp::Time start_;
  rclcpp::TimerBase::SharedPtr timer_;
};

// 1 Hz: where is the robot in world?
class TfReader : public rclcpp::Node
{
public:
  TfReader()
  : Node("tf_reader")
  {
    buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    listener_ = std::make_shared<tf2_ros::TransformListener>(*buffer_);
    timer_ = create_wall_timer(1s, std::bind(&TfReader::read, this));
  }

private:
  void read()
  {
    try {
      const auto t = buffer_->lookupTransform("world", "robot", tf2::TimePointZero);
      // A point one metre ahead of the robot, in world.
      geometry_msgs::msg::PointStamped ahead, seen;
      ahead.point.x = 1.0;
      tf2::doTransform(ahead, seen, t);
      RCLCPP_INFO(
        get_logger(), "robot at (%.2f, %.2f) in world, looking at (%.2f, %.2f)",
        t.transform.translation.x, t.transform.translation.y, seen.point.x, seen.point.y);
    } catch (const tf2::TransformException & e) {
      RCLCPP_INFO(get_logger(), "Not yet: %s", e.what());
    }
  }

  std::unique_ptr<tf2_ros::Buffer> buffer_;
  std::shared_ptr<tf2_ros::TransformListener> listener_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto publisher = std::make_shared<TfPublisher>();
  auto reader = std::make_shared<TfReader>();
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(publisher);
  executor.add_node(reader);
  executor.spin();
  rclcpp::shutdown();
  return 0;
}
