import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    cfg = os.path.join(get_package_share_directory('robot_bringup'), 'config')

    return LaunchDescription([
        Node(package='robot_bridge', executable='bridge_node',
             name='robot_bridge', output='screen',
             parameters=[os.path.join(cfg, 'bridge.yaml')]),
        Node(package='robot_control', executable='control_node',
             name='control_node', output='screen',
             parameters=[os.path.join(cfg, 'limits.yaml')]),
        Node(package='rosbridge_server', executable='rosbridge_websocket',
             name='rosbridge', output='screen',
             parameters=[{'port': 9090}]),
        Node(package='robot_bridge', executable='scratch_adapter',
             name='scratch_adapter', output='screen',
             parameters=[os.path.join(cfg, 'limits.yaml')]),
    ])