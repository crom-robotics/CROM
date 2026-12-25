#!/usr/bin/env python3
import math

from geometry_msgs.msg import PointStamped, TransformStamped
import rclpy
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.time import Time
from tf2_geometry_msgs import do_transform_point
from tf2_ros import Buffer, TransformBroadcaster, TransformException, TransformListener


class TfPublisher(Node):
    """100 Hz: the robot goes round the origin of world."""

    def __init__(self):
        super().__init__('tf_publisher')
        self.broadcaster = TransformBroadcaster(self)
        self.start = self.get_clock().now()
        self.timer = self.create_timer(0.01, self.publish)

    def publish(self):
        stamp = self.get_clock().now()
        angle = 0.5 * (stamp - self.start).nanoseconds / 1e9
        t = TransformStamped()
        t.header.stamp = stamp.to_msg()
        t.header.frame_id = 'world'
        t.child_frame_id = 'robot'
        t.transform.translation.x = 2.0 * math.cos(angle)
        t.transform.translation.y = 2.0 * math.sin(angle)
        t.transform.rotation.z = math.sin(angle / 2)
        t.transform.rotation.w = math.cos(angle / 2)
        self.broadcaster.sendTransform(t)


class TfReader(Node):
    """1 Hz: where is the robot in world?"""

    def __init__(self):
        super().__init__('tf_reader')
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.timer = self.create_timer(1.0, self.read)

    def read(self):
        try:
            t = self.buffer.lookup_transform('world', 'robot', Time())
            p = t.transform.translation
            ahead = PointStamped()
            ahead.point.x = 1.0  # a point one metre ahead of the robot, in world
            seen = do_transform_point(ahead, t).point
            self.get_logger().info(
                f'robot at ({p.x:.2f}, {p.y:.2f}) in world, looking at ({seen.x:.2f}, {seen.y:.2f})')
        except TransformException as e:
            self.get_logger().info(f'Not yet: {e}')


def main():
    try:
        with rclpy.init():
            executor = SingleThreadedExecutor()
            executor.add_node(TfPublisher())
            executor.add_node(TfReader())
            executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
