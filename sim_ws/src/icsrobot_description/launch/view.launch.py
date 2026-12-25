"""ROS2 版 view.launch：只显示模型，不开 MoveIt、不开 Gazebo。

用法:
    ros2 launch icsrobot_description view.launch.py
    ros2 launch icsrobot_description view.launch.py gui:=false rviz:=false
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('icsrobot_description')
    urdf = os.path.join(share, 'urdf', 'icsrobot_description.urdf')
    rviz = os.path.join(share, 'rviz', 'view.rviz')
    with open(urdf, 'r', encoding='utf-8') as f:
        robot_description = f.read()

    gui = LaunchConfiguration('gui')
    use_rviz = LaunchConfiguration('rviz')

    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true',
                              description='是否启动关节滑块'),
        DeclareLaunchArgument('rviz', default_value='true',
                              description='是否启动 RViz2'),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': robot_description}], output='screen'),
        Node(package='joint_state_publisher_gui', executable='joint_state_publisher_gui',
             condition=IfCondition(gui), output='screen'),
        Node(package='rviz2', executable='rviz2', arguments=['-d', rviz],
             condition=IfCondition(use_rviz), output='screen'),
    ])
