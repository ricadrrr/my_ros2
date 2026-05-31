from launch import LaunchDescription
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.actions import Node
from launch.substitutions import Command
import os
from ament_index_python.packages import get_package_share_path
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():

    urdf_path = os.path.join(
        get_package_share_path("my_robot_description"), "urdf", "benben.urdf.xacro"
    )  # 找到 my_robot_description 包的共享目录，然后拼上 urdf/benben.urdf，形成一个完整的文件路径。

    rviz_config_path = os.path.join(
        get_package_share_path("my_robot_description"), "rviz", "urdf_config.rviz"
    )
    # 先找到 config 文件的路径
    bridge_config = PathJoinSubstitution(
        [FindPackageShare("my_robot_bringup"), "config", "bridge.yaml"]
    )

    robot_description = ParameterValue(Command(["xacro ", urdf_path]), value_type=str)

    robot_state_publisher_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[{"robot_description": robot_description}],
    )

    rviz2_node = Node(
        package="rviz2", executable="rviz2", arguments=["-d", rviz_config_path]
    )

    gazebo_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [
                PathJoinSubstitution(
                    [FindPackageShare("ros_gz_sim"), "launch", "gz_sim.launch.py"]
                )
            ]
        ),
        launch_arguments={"gz_args": "empty.sdf -r "}.items(),
    )

    create_entity_node = Node(
        package="ros_gz_sim",
        executable="create",
        arguments=["-string", Command(["xacro ", urdf_path])],
        output="screen",
    )

    bridge_node = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        arguments=[
            "--ros-args",
            "-p",
            ["config_file:=", bridge_config],  # 列表形式拼接，系统会自动解析
        ],
        output="screen",
    )

    return LaunchDescription(
        [
            robot_state_publisher_node,
            gazebo_launch,
            create_entity_node,
            bridge_node,
            rviz2_node,
        ]
    )
