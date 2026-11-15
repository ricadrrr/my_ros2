import rclpy
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint


class TrajectoryTestNode(Node):
    def __init__(self):
        super().__init__("benben_trajectory_test")
        self.pub = self.create_publisher(
            JointTrajectory,
            "/joint_trajectory_controller/joint_trajectory",
            10
        )
        self.timer = self.create_timer(2.0, self.publish_trajectory)
        self.sent = False

    def publish_trajectory(self):
        if self.sent:
            return
        self.sent = True

        msg = JointTrajectory()
        msg.joint_names = ["Joint_1", "Joint_2", "Joint_3", "Joint_4"]

        p1 = JointTrajectoryPoint()
        p1.positions = [0.0, 0.0, 0.0, 0.0]
        p1.time_from_start.sec = 0
        p1.time_from_start.nanosec = 0

        p2 = JointTrajectoryPoint()
        p2.positions = [1.5, -1.0, 0.8, 0.5]
        p2.time_from_start.sec = 3
        p2.time_from_start.nanosec = 0

        p3 = JointTrajectoryPoint()
        p3.positions = [0.0, 0.0, 0.0, 0.0]
        p3.time_from_start.sec = 6
        p3.time_from_start.nanosec = 0

        msg.points = [p1, p2, p3]

        self.pub.publish(msg)
        self.get_logger().info("已发送测试轨迹")


def main(args=None):
    rclpy.init(args=args)
    node = TrajectoryTestNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
