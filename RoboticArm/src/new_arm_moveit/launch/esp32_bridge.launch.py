#!/usr/bin/env python3
"""
Launch file for ESP32 hardware bridge with trajectory downsampling
Starts both action_to_topic_bridge and trajectory_downsampler nodes
"""

from launch import LaunchDescription
from launch_ros.actions import Node
import os
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    pkg_name = 'new_arm_moveit'
    scripts_dir = os.path.join(get_package_share_directory(pkg_name), '..', '..', '..', 'src', pkg_name, 'scripts')
    
    return LaunchDescription([
        # Action-to-topic bridge (receives MoveIt actions, publishes full trajectories)
        Node(
            package=pkg_name,
            executable='action_to_topic_bridge.py',
            name='action_to_topic_bridge',
            output='screen',
            parameters=[{
                'use_sim_time': False
            }]
        ),
        
        # Trajectory downsampler (receives full trajectories, sends goal positions to ESP32)
        Node(
            package=pkg_name,
            executable='trajectory_downsampler.py',
            name='trajectory_downsampler',
            output='screen',
            parameters=[{
                'use_sim_time': False
            }]
        ),
    ])
