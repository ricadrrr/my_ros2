#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from example_interfaces.srv import AddTwoInts


def main(args=None):
    rclpy.init(args=args)
    node = Node("add_two_ints_client_no_oop")
    client = node.create_client(AddTwoInts, "servicename")
    while not client.wait_for_service(1.0):
        node.get_logger.warn("waiting for server")

    request = AddTwoInts.Request()
    request.a = 1
    request.b = 2

    future = client.call_async(request)

    rclpy.spin_until_future_complete(node, future)  # 让一个已经旋转的节点继续旋转
    response = future.result()
    node.get_logger.info(
        str(request.a) + "+" + str(request.b) + "=" + str(response.sum)
    )

    rclpy.spin(node)  # 阻塞式处理事件循环
    rclpy.shutdown()


if __name__ == "__main__":
    main()
