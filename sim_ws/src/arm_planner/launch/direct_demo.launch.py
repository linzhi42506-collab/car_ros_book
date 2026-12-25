"""最简版本的仿真验证：MoveJ（一次逆解 + 关节插值）。

    ros2 launch arm_planner direct_demo.launch.py
    ros2 launch arm_planner direct_demo.launch.py target:=0.42,0.05,0.03
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    desc = get_package_share_directory('icsrobot_description')
    urdf = os.path.join(desc, 'urdf', 'icsrobot_description.urdf')
    rviz = os.path.join(desc, 'rviz', 'view.rviz')
    with open(urdf, 'r', encoding='utf-8') as f:
        robot_description = f.read()

    return LaunchDescription([
        DeclareLaunchArgument('target', default_value='0.40,0.00,0.05'),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': robot_description}], output='screen'),
        Node(package='rviz2', executable='rviz2', arguments=['-d', rviz], output='screen'),
        Node(package='arm_planner', executable='direct_node',
             parameters=[{'auto_target': LaunchConfiguration('target')}], output='screen'),
    ])
