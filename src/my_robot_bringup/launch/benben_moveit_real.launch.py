"""真机 + MoveIt move_group，无 RViz / Gazebo。

树莓派:
  ros2 launch my_robot_bringup benben_moveit_real.launch.py

另开终端:
  ros2 run py_pkg goto_named_pose -- --to pose1
"""

from launch import LaunchDescription
from launch.substitutions import Command
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

import os
from ament_index_python.packages import get_package_share_path
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    urdf_path = os.path.join(
        get_package_share_path("my_robot_description"),
        "urdf",
        "benben.urdf.xacro",
    )
    controller_config = os.path.join(
        get_package_share_path("my_robot_bringup"),
        "config",
        "benben_controllers.yaml",
    )

    robot_description = ParameterValue(
        Command(["xacro ", urdf_path]),
        value_type=str,
    )

    moveit_config = (
        MoveItConfigsBuilder("benben", package_name="my_robot_moveit_config")
        .robot_description(file_path=urdf_path)
        .to_moveit_configs()
    )

    # 先起 controller_manager：打开 CAN 后立刻使能，不等 Timer
    controller_manager = Node(
        package="controller_manager",
        executable="ros2_control_node",
        parameters=[
            {"robot_description": robot_description},
            controller_config,
        ],
        output="screen",
    )

    robot_state_pub = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[{"robot_description": robot_description}],
        output="screen",
    )

    # 立刻 spawn，spawner 自己等 CM 就绪（不再傻等 3~4 秒）
    jsb_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "joint_state_broadcaster",
            "-c", "/controller_manager",
            "--controller-manager-timeout", "30",
        ],
        output="screen",
    )
    jtc_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "joint_trajectory_controller",
            "-c", "/controller_manager",
            "--controller-manager-timeout", "30",
        ],
        output="screen",
    )

    move_group_node = Node(
        package="moveit_ros_move_group",
        executable="move_group",
        output="screen",
        parameters=[
            moveit_config.to_dict(),
            {
                "use_sim_time": False,
                # 真机跟不上规划时间表时放宽，避免 TIMED_OUT 中途掐断
                "trajectory_execution.allowed_execution_duration_scaling": 3.0,
                "trajectory_execution.allowed_goal_duration_margin": 10.0,
                "trajectory_execution.allowed_start_tolerance": 0.15,
            },
        ],
    )

    return LaunchDescription([
        controller_manager,
        robot_state_pub,
        jsb_spawner,
        jtc_spawner,
        move_group_node,
    ])
