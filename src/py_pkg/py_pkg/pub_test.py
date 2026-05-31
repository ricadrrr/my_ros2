#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from example_interfaces.msg import String


class MyNode(Node):
    def __init__(self, node_name):
        super().__init__(node_name)
        self.publisher = self.create_publisher(String, "py_topic", 10)  # 队列大小缓冲区
        self.timer = self.create_timer(1, self.publish_news)
        self.get_logger().info("topic has been started")

    def publish_news(self):
        msg = String()
        msg.data = "hello"
        self.publisher.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = MyNode("pub_test")
    rclpy.spin(node)
    rclpy.shutdown()


if __name__ == "__main__":
    main()
