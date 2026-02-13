from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    
    # Bridge node that converts actions to topics for ESP32
    bridge_node = Node(
        package='new_arm_moveit',
        executable='action_to_topic_bridge.py',
        name='action_to_topic_bridge',
        output='screen',
        parameters=[],
    )

    return LaunchDescription([
        bridge_node
    ])
