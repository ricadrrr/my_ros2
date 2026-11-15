"""MoveIt 命名位姿（无 RViz）。只走 move_group 的 move_action，和 RViz Plan+Execute 同一条路。

仿真:
  ros2 launch my_robot_moveit_config benben_moveit_gazebo.launch.py use_rviz:=false
  ros2 run py_pkg goto_named_pose -- --to pose1

真机（务必先更新本脚本，不要用带 --min-duration 的旧版）:
  ros2 launch my_robot_bringup benben_moveit_real.launch.py
  ros2 run py_pkg goto_named_pose -- --to pose1
"""

from __future__ import annotations

import argparse
import sys
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import (
    Constraints,
    JointConstraint,
    MotionPlanRequest,
    PlanningOptions,
    MoveItErrorCodes,
)
from sensor_msgs.msg import JointState


JOINT_NAMES = ["Joint_1", "Joint_2", "Joint_3", "Joint_4"]
GROUP_NAME = "benbenarm"

NAMED_POSES = {
    "home": [0.0, 0.0, 0.0, 0.0],
    "pose1": [-0.3123, -2.2686, 0.5448, 0.0],
    "pose2": [-1.5613, -2.0834, 0.5187, 0.0],
}

ERROR_NAMES = {
    1: "SUCCESS",
    -1: "PLANNING_FAILED",
    -2: "INVALID_MOTION_PLAN",
    -4: "CONTROL_FAILED",
    -6: "TIMED_OUT",
    -10: "START_STATE_IN_COLLISION",
    -12: "GOAL_IN_COLLISION",
    -26: "START_STATE_INVALID",
    -27: "GOAL_STATE_INVALID",
}


class GotoNamedPose(Node):
    def __init__(self, vel_scale: float, acc_scale: float, planning_time: float):
        super().__init__("goto_named_pose")
        self.vel_scale = vel_scale
        self.acc_scale = acc_scale
        self.planning_time = planning_time
        self._move_client = ActionClient(self, MoveGroup, "move_action")
        self._joint_state = None
        self.create_subscription(JointState, "/joint_states", self._js_cb, 10)

    def _js_cb(self, msg: JointState):
        self._joint_state = msg

    def wait_for_joint_states(self, timeout: float = 15.0) -> bool:
        end = time.time() + timeout
        while rclpy.ok() and self._joint_state is None and time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.1)
        return self._joint_state is not None

    def current_positions(self) -> list[float] | None:
        for _ in range(20):
            rclpy.spin_once(self, timeout_sec=0.05)
            if self._joint_state is None:
                continue
            pos = []
            ok = True
            for name in JOINT_NAMES:
                if name not in self._joint_state.name:
                    ok = False
                    break
                idx = self._joint_state.name.index(name)
                pos.append(float(self._joint_state.position[idx]))
            if ok:
                return pos
        return None

    def verify_reached(
        self,
        start: list[float],
        target: list[float],
        tol: float = 0.12,
    ) -> bool:
        """MoveIt 报 SUCCESS 不等于电机真到位；必须核对 /joint_states。"""
        end = self.current_positions()
        if end is None:
            self.get_logger().error("无法读取最终关节角，不能当作成功")
            return False

        errs = [abs(e - t) for e, t in zip(end, target)]
        self.get_logger().info(
            "到位检查: 最终=["
            + ", ".join(f"{v:.3f}" for v in end)
            + "] 误差=["
            + ", ".join(f"{v:.3f}" for v in errs)
            + "]"
        )

        # 目标差很大，但几乎没动 → 中途失能/故障
        need_move = [abs(t - s) for s, t in zip(start, target)]
        moved = [abs(e - s) for s, e in zip(start, end)]
        for i, name in enumerate(JOINT_NAMES):
            if need_move[i] > 0.3 and moved[i] < 0.05:
                self.get_logger().error(
                    f"{name} 应动 {need_move[i]:.2f} rad，实际只动 {moved[i]:.3f}，"
                    "电机可能已失能/故障。MoveIt 的 SUCCESS 不可信！"
                )
                return False

        for i, name in enumerate(JOINT_NAMES):
            if errs[i] > tol:
                self.get_logger().error(
                    f"{name} 未到位: 误差 {errs[i]:.3f} > {tol} rad（可能中途掉使能）"
                )
                return False
        return True

    def go(self, pose_name: str) -> bool:
        if not self.wait_for_joint_states():
            self.get_logger().error("未收到 /joint_states")
            return False

        self.get_logger().info("MoveIt: 等待 move_action ...")
        if not self._move_client.wait_for_server(timeout_sec=20.0):
            self.get_logger().error(
                "没有 move_group。真机请: ros2 launch my_robot_bringup benben_moveit_real.launch.py"
            )
            return False

        target = list(NAMED_POSES[pose_name])
        if self._joint_state is not None and "Joint_4" in self._joint_state.name:
            idx = self._joint_state.name.index("Joint_4")
            target[3] = float(self._joint_state.position[idx])

        cur = self.current_positions()
        if cur is None:
            self.get_logger().error("读不到当前关节角")
            return False


        goal_constraints = Constraints()
        goal_constraints.name = pose_name
        for name, value in zip(JOINT_NAMES, target):
            jc = JointConstraint()
            jc.joint_name = name
            jc.position = value
            jc.tolerance_above = 0.02
            jc.tolerance_below = 0.02
            jc.weight = 1.0
            goal_constraints.joint_constraints.append(jc)

        request = MotionPlanRequest()
        request.group_name = GROUP_NAME
        request.num_planning_attempts = 10
        request.allowed_planning_time = self.planning_time
        request.max_velocity_scaling_factor = self.vel_scale
        request.max_acceleration_scaling_factor = self.acc_scale
        request.goal_constraints.append(goal_constraints)
        request.start_state.is_diff = True

        options = PlanningOptions()
        options.plan_only = False
        options.replan = False

        goal = MoveGroup.Goal()
        goal.request = request
        goal.planning_options = options

        self.get_logger().warn(
            "MoveIt 规划并执行 -> "
            + pose_name
            + " | 当前=["
            + ", ".join(f"{v:.3f}" for v in cur)
            + "] 目标=["
            + ", ".join(f"{v:.3f}" for v in target)
            + f"] vel={self.vel_scale} acc={self.acc_scale}"
        )

        send_future = self._move_client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, send_future)
        goal_handle = send_future.result()
        if goal_handle is None or not goal_handle.accepted:
            self.get_logger().error("MoveIt goal 被拒绝")
            return False

        self.get_logger().info("MoveIt 执行中...")
        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future)
        wrapped = result_future.result()
        if wrapped is None:
            self.get_logger().error("未拿到 MoveIt 结果")
            return False

        code = wrapped.result.error_code.val
        if code != MoveItErrorCodes.SUCCESS:
            name = ERROR_NAMES.get(code, str(code))
            self.get_logger().error(f"MoveIt 失败: {name} ({code})")
            return False

        # 控制器可能“时间到了就报成功”，电机失能时也会 SUCCESS —— 必须实测到位
        if not self.verify_reached(cur, target):
            self.get_logger().error(
                "MoveIt 报成功但关节未到位。请检查电机是否失能/红灯，托住机械臂！"
            )
            return False

        self.get_logger().info("MoveIt 完成，关节已确认到位")
        return True



def parse_args(argv):
    p = argparse.ArgumentParser(description="MoveIt 命名位姿（无 RViz）")
    p.add_argument("--to", required=True, choices=sorted(NAMED_POSES.keys()))
    p.add_argument(
        "--vel-scale",
        type=float,
        default=0.65,
        help="MoveIt 速度缩放，默认 0.65",
    )
    p.add_argument(
        "--acc-scale",
        type=float,
        default=0.65,
        help="MoveIt 加速度缩放，默认 0.65",
    )
    p.add_argument(
        "--planning-time",
        type=float,
        default=15.0,
        help="规划超时（秒），默认 15",
    )
    return p.parse_args(argv)


def main(args=None):
    rclpy.init(args=args)
    argv = sys.argv[1:]
    if "--" in argv:
        argv = argv[argv.index("--") + 1:]
    cli = parse_args(argv)

    vel = min(max(cli.vel_scale, 0.01), 1.0)
    acc = min(max(cli.acc_scale, 0.01), 1.0)

    node = GotoNamedPose(vel, acc, cli.planning_time)
    try:
        ok = node.go(cli.to)
    finally:
        node.destroy_node()
        rclpy.shutdown()
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
