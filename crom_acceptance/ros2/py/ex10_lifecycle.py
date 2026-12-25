#!/usr/bin/env python3
import rclpy
from rclpy.lifecycle import Node, TransitionCallbackReturn
from rclpy.signals import SignalHandlerOptions


class Blinker(Node):

    def __init__(self):
        super().__init__('blinker')
        self.timer = None

    def on_configure(self, state):
        self.get_logger().info('on_configure')
        return TransitionCallbackReturn.SUCCESS

    def on_activate(self, state):
        self.get_logger().info('on_activate')
        self.timer = self.create_timer(1.0, lambda: self.get_logger().info('Active'))
        return TransitionCallbackReturn.SUCCESS

    def on_deactivate(self, state):
        self.get_logger().info('on_deactivate')
        self.destroy_timer(self.timer)
        return TransitionCallbackReturn.SUCCESS

    def on_shutdown(self, state):
        self.get_logger().info(f'on_shutdown (from {state.label})')
        return TransitionCallbackReturn.SUCCESS


def main():
    # Ctrl-C is a KeyboardInterrupt: the context stays valid for the last transitions.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = Blinker()
    node.trigger_configure()
    node.trigger_activate()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.trigger_deactivate()
        node.trigger_shutdown()
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
