#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from example_interfaces.srv import AddTwoInts


class MyNode(Node):
    def __init__(self, node_name):
        super().__init__(node_name)  # 调用父类的构造函数
        self.server = self.create_service(
            AddTwoInts, "service_name", self.callback_add_two_ints
        )

    def callback_add_two_ints(
        self, request: AddTwoInts.Request, response: AddTwoInts.Response
    ):
        response.sum = request.a + request.b
        self.get_logger().info(
            str(request.a) + "+" + str(request.b) + "=" + str(response.sum)
        )
        return response


def main(args=None):
    rclpy.init(args=args)
    node = MyNode("add_two_ints_server")
    rclpy.spin(node)
    rclpy.shutdown()


if __name__ == "__main__":
    main()
