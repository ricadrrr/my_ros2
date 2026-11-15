import sys
import os

# 让 ROS2 环境能 import Benben
sys.path.insert(0, os.path.expanduser("~/Desktop/why/Benben"))

import rclpy
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from BCL.benbenrobot import Benben
import numpy as np


class BenbenPublisher(Node):
    def __init__(self):
        super().__init__("benben_trajectory_publisher")
        self.pub = self.create_publisher(
            JointTrajectory,
            "/joint_trajectory_controller/joint_trajectory",
            10
        )
        self.robot = Benben()

    def publish_line(self, target, v=0.08, dt=0.01):
        traj = self.robot.line_move(target, v=v, dt=dt)
        self._publish(traj, dt)

    def publish_circle(self, center, radius, v=0.05, dt=0.01):
        traj = self.robot.circle_move(center, radius, v=v, dt=dt)
        self._publish(traj, dt)

    def _publish(self, traj, dt):
        msg = JointTrajectory()
        msg.joint_names = ["Joint_1", "Joint_2", "Joint_3", "Joint_4"]

        num_points = len(traj)
        for i in range(num_points):
            point = JointTrajectoryPoint()
            point.positions = traj[i].tolist()
            sec = int(i * dt)
            nsec = int((i * dt - sec) * 1e9)
            point.time_from_start.sec = sec
            point.time_from_start.nanosec = nsec
            msg.points.append(point)

        self.pub.publish(msg)
        self.get_logger().info(
            f"已发布轨迹：{num_points} 点，"
            f"总时长 {num_points * dt:.1f}s"
        )


def main(args=None):
    rclpy.init(args=args)
    node = BenbenPublisher()

    # 宽松初始姿态
    node.robot.current_q = np.array([0.0, -0.5, -1.2, 0.0])

    # 从命令行读取目标坐标，用法：ros2 run py_pkg benben_publisher x y z
    raw_args = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else sys.argv[1:]
    if len(raw_args) >= 3:
        x, y, z = float(raw_args[0]), float(raw_args[1]), float(raw_args[2])
    else:
        x, y, z = 0.0, -0.15, 0.1

    node.publish_line([x, y, z], v=0.08, dt=0.01)

    rclpy.spin_once(node, timeout_sec=1.0)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
