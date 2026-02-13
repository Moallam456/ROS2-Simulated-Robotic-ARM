# sim.launch.py - FULLY CORRECTED VERSION

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, SetEnvironmentVariable
from launch.substitutions import PathJoinSubstitution, Command, FindExecutable
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue # <-- ADDED IMPORT
from ament_index_python.packages import get_package_share_directory
from launch.launch_description_sources import PythonLaunchDescriptionSource
import os

def generate_launch_description():
    pkg_ros_gz_sim = get_package_share_directory('ros_gz_sim')
    pkg_lab_gazebo = get_package_share_directory('cpkg')

    # --- 1. ROBUST URDF LOADING (FIXED) ---
    
    # 1. Define the path to your URDF file
    urdf_file_path = os.path.join(pkg_lab_gazebo, 'urdf', 'new_arm.urdf')

    # 2. Use Command to invoke 'xacro' to process the file and substitute 'package://' URIs.
    robot_description_content = Command([
        PathJoinSubstitution([FindExecutable(name='xacro')]),
        ' ',
        urdf_file_path
    ])

    # --- 2. START GAZEBO ---

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_ros_gz_sim, 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={'gz_args': '-r empty.sdf'}.items(),
    )

    # --- 3. ROS NODES ---

    # Robot State Publisher - Uses ParameterValue to prevent YAML error and force string type
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': ParameterValue(robot_description_content, 
                                                         value_type=str)}],
        output='screen'
    )

    # Spawn robot in Gazebo
    spawn_entity = Node(
        package='ros_gz_sim',
        executable='create',
        # NOTE: Model name must match the bridge arguments below
        arguments=['-name', 'new_arm', '-topic', '/robot_description'],
        output='screen',
    )

    # Controller manager
    control_node = Node(
        package="controller_manager",
        executable="ros2_control_node",
        parameters=[PathJoinSubstitution([pkg_lab_gazebo, "config", "joint_controller.yaml"])],
        output="screen",
    )

    # Controller spawners
    joint_state_broadcaster_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_state_broadcaster"],
        output='screen'
    )

    arm_controller_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['arm_group_controller'],
        output='screen'
    )

    hand_controller_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['hand_group_controller'],
        output='screen'
    )

    # ROS-GZ Bridge - CRITICAL for communication
    bridge = Node( 
        package='ros_gz_bridge', 
        executable='parameter_bridge', 
        arguments=[ 
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock', 
            # Ensure model name here matches the spawn_entity name above
            f'/world/empty/model/new_arm/joint_state@sensor_msgs/msg/JointState[gz.msgs.Model', 
        ], 
        # Remaps the robot's joint state topic from GZ Sim to the standard ROS /joint_states topic
        remappings=[ 
            ('/world/empty/model/new_arm/joint_state', 'joint_states'), 
        ], 
        output='screen' 
    )

    # --- 4. FINAL RETURN ---

    return LaunchDescription([
        # IMPORTANT: Set environment variable for Gazebo's model path resolution
        SetEnvironmentVariable(
             'GAZEBO_MODEL_PATH',
             os.path.join(pkg_lab_gazebo), # Pointing to the base package share directory
        ),
        gazebo,
        robot_state_publisher,
        spawn_entity,
        bridge,
        control_node,
        joint_state_broadcaster_spawner,
        arm_controller_spawner,
        hand_controller_spawner,
    ])