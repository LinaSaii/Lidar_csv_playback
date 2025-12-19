#!/usr/bin/env python3

from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    # Get the package directory
    pkg_dir = get_package_share_directory('lidar_csv_playback')
    
    # Path to the parameter file
    params_file = os.path.join(pkg_dir, 'config', 'param.yaml')
    
    # Publisher node
    publisher_node = Node(
        package='lidar_csv_playback',
        executable='lidar_csv_publisher',
        name='lidar_publisher',
        parameters=[params_file],
        output='screen',
        emulate_tty=True
    )
    
    # Subscriber node
    subscriber_node = Node(
        package='lidar_csv_playback',
        executable='lidar_subscriber',
        name='lidar_subscriber',
        parameters=[params_file],
        output='screen',
        emulate_tty=True
    )
    
    return LaunchDescription([
        publisher_node,
        subscriber_node
    ])