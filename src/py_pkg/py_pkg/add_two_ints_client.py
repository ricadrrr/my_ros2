#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from example_interfaces.srv import AddTwoInts
from functools import partial


class MyNode(Node):
    def __init__(self, node_name):
        super().__init__(node_name)  # 调用父类的构造函数
        self.client = self.create_client(AddTwoInts, "service_name")

    def callback_add_two_ints(self, a, b):
        while not self.client.wait_for_service(1.0):
            self.get_logger.warn("waiting for server")

        request = AddTwoInts.Request()
        request.a = a
        request.b = b

        future = self.client.call_async(request)
        future.add_done_callback(
            partial(self.callback_call_add_two_ints, request=request)
        )

    def callback_call_add_two_ints(self, future, request):
        response = future.result()
        self.get_logger().info("response:" + str(response.sum))


def main(args=None):
    rclpy.init(args=args)
    node = MyNode("add_two_ints_client")
    node.callback_add_two_ints(2, 7)

    rclpy.spin(node)
    rclpy.shutdown()


if __name__ == "__main__":
    main()
