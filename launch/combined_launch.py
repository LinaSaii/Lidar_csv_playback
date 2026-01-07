#!/usr/bin/env python3

from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    # Get package directories with CORRECT package names
    playback_pkg_dir = get_package_share_directory('lidar_csv_playback')
    dicp_pkg_dir = get_package_share_directory('doppler_icp_stitcher_open3d_pro2')
    
    # Paths to parameter files
    playback_params = os.path.join(playback_pkg_dir, 'config', 'param.yaml')
    dicp_params = os.path.join(dicp_pkg_dir, 'config', 'param.yaml')
    
    # Publisher node 
    publisher_node = Node(
        package='lidar_csv_playback',
        executable='lidar_csv_publisher',  # This should match your executable
        name='lidar_publisher',
        parameters=[dicp_params],  # Use DICP params as you wanted
        output='screen',
        emulate_tty=True
    )
    
    # DICP node - with correct package name
    dicp_node = Node(
        package='doppler_icp_stitcher_open3d_pro2',
        executable='stitch_node',  # From your stitcher_launch.py
        name='doppler_icp_stitcher',
        parameters=[dicp_params],  # Use same DICP params
        output='screen',
        emulate_tty=True
    )
    
    return LaunchDescription([
        publisher_node,
        dicp_node
    ])