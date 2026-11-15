from launch import LaunchDescription
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.actions import Node
from launch.substitutions import Command, LaunchConfiguration
from launch.conditions import IfCondition
import os
from ament_index_python.packages import get_package_share_path
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():

    # ── URDF ──
    urdf_path = os.path.join(
        get_package_share_path("my_robot_description"),
        "urdf", "benben_sim.urdf.xacro"
    )
    robot_description = ParameterValue(Command(["xacro ", urdf_path]), value_type=str)

    # ── MoveIt 配置 ──
    moveit_config = (
        MoveItConfigsBuilder("benben", package_name="my_robot_moveit_config")
        .robot_description(file_path=urdf_path)
        .to_moveit_configs()
    )

    # ── 控制器配置 ──
    controller_config = os.path.join(
        get_package_share_path("my_robot_bringup"),
        "config", "benben_controllers.yaml"
    )
    bridge_config = PathJoinSubstitution(
        [FindPackageShare("my_robot_bringup"), "config", "bridge.yaml"]
    )

    # ── 节点 ──

    # controller_manager（用你手写的配置）
    controller_manager = Node(
        package="controller_manager",
        executable="ros2_control_node",
        parameters=[
            {"robot_description": robot_description},
            controller_config,
        ],
        output="screen",
    )

    # robot_state_publisher
    robot_state_pub = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[{"robot_description": robot_description}],
    )

    # Gazebo
    gazebo_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare("ros_gz_sim"), "launch", "gz_sim.launch.py"
            ])
        ]),
        launch_arguments={"gz_args": "empty.sdf -r"}.items(),
    )

    # 生成模型到 Gazebo
    create_entity = Node(
        package="ros_gz_sim",
        executable="create",
        arguments=["-string", Command(["xacro ", urdf_path])],
        output="screen",
    )

    # bridge
    bridge_node = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        arguments=["--ros-args", "-p", ["config_file:=", bridge_config]],
        output="screen",
    )

    # MoveIt move_group
    move_group = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare("my_robot_moveit_config"),
                "launch", "move_group.launch.py"
            ])
        ]),
        launch_arguments={
            "moveit_config": str(moveit_config.to_dict()),
            "use_sim_time": "true",
        }.items(),
    )

    # RViz（默认开；无界面：use_rviz:=false）
    rviz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare("my_robot_moveit_config"),
                "launch", "moveit_rviz.launch.py"
            ])
        ]),
        launch_arguments={
            "moveit_config": str(moveit_config.to_dict()),
        }.items(),
        condition=IfCondition(LaunchConfiguration("use_rviz")),
    )

    # controller spawners
    jsb_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_state_broadcaster", "-c", "/controller_manager"],
        output="screen",
    )
    jtc_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_trajectory_controller", "-c", "/controller_manager"],
        output="screen",
    )

    delayed_jsb = TimerAction(period=3.0, actions=[jsb_spawner])
    delayed_jtc = TimerAction(period=4.0, actions=[jtc_spawner])

    return LaunchDescription([
        DeclareLaunchArgument(
            "use_rviz",
            default_value="true",
            description="是否启动 RViz；无界面仿真设为 false",
        ),
        controller_manager,
        robot_state_pub,
        gazebo_launch,
        create_entity,
        bridge_node,
        move_group,
        rviz,
        delayed_jsb,
        delayed_jtc,
    ])

