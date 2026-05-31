#!/usr/bin/env python3
import rclpy
from rclpy.node import Node


class MyNode(Node):
    def __init__(self, node_name):
        super().__init__(node_name)  # 调用父类的构造函数
        self.get_logger().info("hello rica")
        self.i = 0
        self.create_timer(1.0, self.timer_callback)

    def timer_callback(self):

        self.get_logger().info(str(self.i))
        self.i += 1


def main(args=None):
    rclpy.init(args=args)
    node = MyNode("py_test")
    rclpy.spin(node)
    rclpy.shutdown()


if __name__ == "__main__":
    main()
