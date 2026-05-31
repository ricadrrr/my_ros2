#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from example_interfaces.msg import String


class MyNode(Node):
    def __init__(self, node_name):
        super().__init__(node_name)
        self.subscriber = self.create_subscription(
            String, "topic", self.callback_news, 10
        )

    def callback_news(self, msg: String):
        self.get_logger().info(msg.data)


def main(args=None):
    rclpy.init(args=args)
    node = MyNode("sub_test")
    rclpy.spin(node)
    rclpy.shutdown()


if __name__ == "__main__":
    main()
