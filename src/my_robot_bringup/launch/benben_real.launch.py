from launch import LaunchDescription
from launch.substitutions import Command
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

import os

from ament_index_python.packages import get_package_share_path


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

    # 真机底层：打开 CAN 后立刻使能，不等 Timer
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

    joint_state_broadcaster_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "joint_state_broadcaster",
            "-c", "/controller_manager",
            "--controller-manager-timeout", "30",
        ],
        output="screen",
    )

    joint_trajectory_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "joint_trajectory_controller",
            "-c", "/controller_manager",
            "--controller-manager-timeout", "30",
        ],
        output="screen",
    )

    return LaunchDescription([
        controller_manager,
        robot_state_pub,
        joint_state_broadcaster_spawner,
        joint_trajectory_controller_spawner,
    ])
