from launch import LaunchDescription
from launch.substitutions import PathJoinSubstitution
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    pkg = get_package_share_directory('cpkg')

    # Load the URDF file
    urdf_path = os.path.join(pkg, 'urdf', 'new_arm.urdf')
    with open(urdf_path, 'r') as f:
        robot_description = f.read()

    # Path to RViz config
    rviz_config = PathJoinSubstitution(
        [FindPackageShare('cpkg'), 'config', 'robot_display.rviz']
    )

    # Robot State Publisher
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description}],
        output='screen'
    )

    # Use joint_state_publisher_gui 
    joint_state_publisher_gui = Node(
        package='joint_state_publisher_gui',
        executable='joint_state_publisher_gui',
        name='joint_state_publisher_gui',
        output='screen'
    )

    # RViz node
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', rviz_config],
        output='screen'
    )

    return LaunchDescription([
        robot_state_publisher,
        joint_state_publisher_gui,  # This creates the automatic sliders
        rviz_node,
    ])