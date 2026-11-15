"""Benben 真机单关节安全测试。

默认只动 Joint_2：与 URDF 同一坐标系，J2 限位 [-4.19,0]，默认 delta=-0.15（只许负向）。
"""

import argparse
import math
import sys

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint


JOINT_NAMES = ["Joint_1", "Joint_2", "Joint_3", "Joint_4"]

# 与 benben_ros2_control.xacro 中限位一致
# 与 URDF 限位一致（仿真/真机同一套关节角）
JOINT_LIMITS = {
    "Joint_1": (-6.28, 6.28),
    "Joint_2": (-4.19, 0.0),  # 只许负向（URDF + 实物）
    "Joint_3": (-1.75, 2.97),
    "Joint_4": (-2.97, 2.97),
}


def adjust_delta(joint_name: str, start: float, delta: float) -> float:
    """把目标限制在 URDF 限位内。Joint_2 禁止正方向增量。"""
    lo, hi = JOINT_LIMITS[joint_name]

    if joint_name == "Joint_2" and delta > 0:
        delta = -abs(delta)

    goal = start + delta
    if goal > hi:
        delta = (hi - 0.02) - start
    elif goal < lo:
        delta = (lo + 0.02) - start

    if joint_name == "Joint_2" and delta > 0:
        delta = -abs(delta) if start > lo + 0.05 else 0.0

    return delta


class SafeJointTestNode(Node):
    def __init__(
        self,
        joint_name: str,
        delta: float,
        velocity: float,
        start_positions: list[float],
    ):
        super().__init__("benben_safe_joint_test")
        self.joint_name = joint_name
        self.delta = delta
        self.velocity = velocity
        self.start_positions = list(start_positions)
        self.publisher = self.create_publisher(
            JointTrajectory,
            "/joint_trajectory_controller/joint_trajectory",
            10,
        )
        self.publish_count = 0
        self.max_publishes = 3
        self.timer = self.create_timer(0.5, self.publish_tick)
        self.done = False
        self.duration = 0.0
        self.hold_time = 0.0
        self.goal_positions = []
        self._prepare_trajectory()

    def _prepare_trajectory(self):
        joint_index = JOINT_NAMES.index(self.joint_name)
        self.goal_positions = list(self.start_positions)
        self.goal_positions[joint_index] = (
            self.start_positions[joint_index] + self.delta
        )

        distance = abs(self.delta)
        self.duration = distance / self.velocity if self.velocity > 1e-6 else 1.0
        self.duration = max(0.5, min(self.duration, 30.0))
        self.hold_time = self.duration + 0.5

        cruise = math.copysign(self.velocity, self.delta)
        self.cruise_vel = [0.0] * len(JOINT_NAMES)
        self.cruise_vel[joint_index] = cruise
        self.zero_vel = [0.0] * len(JOINT_NAMES)
        self.joint_index = joint_index

    def _make_msg(self) -> JointTrajectory:
        msg = JointTrajectory()
        msg.joint_names = list(JOINT_NAMES)
        msg.header.stamp = self.get_clock().now().to_msg()

        start = JointTrajectoryPoint()
        start.positions = list(self.start_positions)
        start.velocities = list(self.cruise_vel)
        start.time_from_start.sec = 0
        start.time_from_start.nanosec = 0

        goal = JointTrajectoryPoint()
        goal.positions = list(self.goal_positions)
        goal.velocities = list(self.cruise_vel)
        goal.time_from_start.sec = int(self.duration)
        goal.time_from_start.nanosec = int(
            (self.duration - int(self.duration)) * 1e9
        )

        hold = JointTrajectoryPoint()
        hold.positions = list(self.goal_positions)
        hold.velocities = list(self.zero_vel)
        hold.time_from_start.sec = int(self.hold_time)
        hold.time_from_start.nanosec = int(
            (self.hold_time - int(self.hold_time)) * 1e9
        )

        msg.points = [start, goal, hold]
        return msg

    def publish_tick(self):
        if self.done:
            return

        self.publisher.publish(self._make_msg())
        self.publish_count += 1

        if self.publish_count == 1:
            self.get_logger().warn(
                f"已发送安全测试轨迹：{self.joint_name} "
                f"{self.start_positions[self.joint_index]:.4f} -> "
                f"{self.goal_positions[self.joint_index]:.4f} rad "
                f"(delta={self.delta:+.4f}), |v|≈{self.velocity:.3f} rad/s, "
                f"duration={self.duration:.2f}s。到位后停住。请观察真机，随时准备断电。"
            )

        if self.publish_count >= self.max_publishes:
            self.timer.cancel()
            self.exit_timer = self.create_timer(self.hold_time + 1.0, self.finish)

    def finish(self):
        if self.done:
            return
        self.done = True
        self.exit_timer.cancel()
        self.get_logger().info(
            "安全测试结束。请再执行: ros2 topic echo /joint_states --once "
            "核对目标关节是否变化。若要再动一次，直接再次运行本节点"
            "（靠近限位会自动反向）。"
        )
        rclpy.shutdown()


class JointStateWaiter(Node):
    """等待一帧 /joint_states，作为轨迹起点。"""

    def __init__(self):
        super().__init__("benben_safe_joint_test_waiter")
        self.positions = None
        self.subscription = self.create_subscription(
            JointState,
            "/joint_states",
            self._callback,
            10,
        )

    def _callback(self, msg: JointState):
        if self.positions is not None:
            return
        positions = []
        for name in JOINT_NAMES:
            if name not in msg.name:
                self.get_logger().error(f"/joint_states 缺少 {name}")
                return
            idx = msg.name.index(name)
            if idx >= len(msg.position):
                self.get_logger().error(f"/joint_states 中 {name} 无 position")
                return
            positions.append(float(msg.position[idx]))
        self.positions = positions


def wait_for_joint_states(timeout_sec: float = 10.0):
    waiter = JointStateWaiter()
    deadline = waiter.get_clock().now().nanoseconds + int(timeout_sec * 1e9)
    while rclpy.ok() and waiter.positions is None:
        rclpy.spin_once(waiter, timeout_sec=0.1)
        if waiter.get_clock().now().nanoseconds > deadline:
            break
    positions = waiter.positions
    waiter.destroy_node()
    return positions


def parse_args(argv):
    parser = argparse.ArgumentParser(
        description=(
            "Benben 单关节安全测试：与 URDF/仿真同一关节角。"
            "默认 Joint_2 delta=-0.15（只许负向）。"
        )
    )
    parser.add_argument(
        "--joint",
        default="Joint_2",
        choices=JOINT_NAMES,
        help="要测试的关节名，默认 Joint_2",
    )
    parser.add_argument(
        "--delta",
        type=float,
        default=-0.15,
        help="相对当前角度的增量；Joint_2 默认 -0.15",
    )
    parser.add_argument(
        "--velocity",
        type=float,
        default=0.05,
        help="平均速度幅值，单位 rad/s，默认 0.05",
    )
    parser.add_argument(
        "--timeout",
        type=float,
        default=10.0,
        help="等待 /joint_states 的超时时间，秒",
    )
    return parser.parse_args(argv)


def main(args=None):
    rclpy.init(args=args)
    argv = sys.argv[1:]
    if "--" in argv:
        argv = argv[argv.index("--") + 1:]
    cli = parse_args(argv)

    if cli.velocity <= 0.0:
        print("velocity 必须 > 0", file=sys.stderr)
        rclpy.shutdown()
        return 1

    if math.isclose(cli.delta, 0.0):
        print("delta 为 0，无运动，退出", file=sys.stderr)
        rclpy.shutdown()
        return 0

    print("等待 /joint_states 作为起点（请先启动 benben_real.launch.py）...")
    start_positions = wait_for_joint_states(cli.timeout)
    if start_positions is None:
        print(
            f"超时 {cli.timeout:.1f}s 未收到完整 /joint_states，请确认真机 launch 已启动。",
            file=sys.stderr,
        )
        rclpy.shutdown()
        return 1

    print(
        "当前关节角: "
        + ", ".join(f"{n}={p:.4f}" for n, p in zip(JOINT_NAMES, start_positions))
    )

    joint_index = JOINT_NAMES.index(cli.joint)
    start = start_positions[joint_index]
    delta = adjust_delta(cli.joint, start, cli.delta)
    if not math.isclose(delta, cli.delta):
        print(
            f"目标会靠近/超出限位，已自动调整 delta: {cli.delta:+.4f} -> {delta:+.4f}"
        )

    if abs(delta) < 0.02:
        print("可运动空间太小，退出", file=sys.stderr)
        rclpy.shutdown()
        return 1

    node = SafeJointTestNode(
        cli.joint,
        delta,
        cli.velocity,
        start_positions,
    )

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        if node.context.ok():
            node.get_logger().warn("用户中断安全测试节点")
    finally:
        if node.context.ok():
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

    return 0


if __name__ == "__main__":
    sys.exit(main())
