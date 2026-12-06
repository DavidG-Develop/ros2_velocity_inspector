from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from pathlib import Path


def generate_launch_description():
    nodes = [Node(package='ros2_velocity_inspector', executable='demo',
                  namespace='velocity_inspector_demo', name=role,
                  parameters=[{'role': role}], output='screen')
             for role in ['source', 'filter', 'base']]
    config = Path(get_package_share_directory('ros2_velocity_inspector')) / 'config' / 'demo.rviz'
    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true'), *nodes,
        Node(package='rviz2', executable='rviz2', arguments=['-d', str(config)],
             condition=IfCondition(LaunchConfiguration('rviz')), output='screen')])
