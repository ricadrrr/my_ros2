from launch import LaunchDescription
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.actions import Node
from launch.substitutions import Command
import os
from ament_index_python.packages import get_package_share_path
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():

    urdf_path = os.path.join(
        get_package_share_path("my_robot_description"),
        "urdf", "benben_sim.urdf.xacro"
    )

    controller_config = os.path.join(
        get_package_share_path("my_robot_bringup"),
        "config", "benben_controllers.yaml"
    )

    bridge_config = PathJoinSubstitution(
        [FindPackageShare("my_robot_bringup"), "config", "bridge.yaml"]
    )

    robot_description = ParameterValue(
        Command(["xacro ", urdf_path]), value_type=str
    )

    # controller_manager（ros2_control_node）
    controller_manager = Node(
        package="controller_manager",
        executable="ros2_control_node",
        parameters=[
            {"robot_description": robot_description},
            controller_config
        ],
        output="screen"
    )

    # robot_state_publisher
    robot_state_pub = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[{"robot_description": robot_description}]
    )

    # Gazebo
    gazebo_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare("ros_gz_sim"),
                "launch", "gz_sim.launch.py"
            ])
        ]),
        launch_arguments={"gz_args": "empty.sdf -r"}.items()
    )

    # 生成模型到 Gazebo
    create_entity = Node(
        package="ros_gz_sim",
        executable="create",
        arguments=["-string", Command(["xacro ", urdf_path])],
        output="screen"
    )

    # bridge：关节状态 + 控制指令双向桥接
    bridge_node = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        arguments=[
            "--ros-args",
            "-p", ["config_file:=", bridge_config],
        ],
        output="screen"
    )

    # spawners
    jsb_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_state_broadcaster", "-c", "/controller_manager"],
        output="screen"
    )

    jtc_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_trajectory_controller", "-c", "/controller_manager"],
        output="screen"
    )

    delayed_jsb = TimerAction(period=3.0, actions=[jsb_spawner])
    delayed_jtc = TimerAction(period=4.0, actions=[jtc_spawner])

    return LaunchDescription([
        controller_manager,
        robot_state_pub,
        gazebo_launch,
        create_entity,
        bridge_node,
        delayed_jsb,
        delayed_jtc
    ])
