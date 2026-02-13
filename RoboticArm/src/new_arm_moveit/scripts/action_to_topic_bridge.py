#!/usr/bin/env python3
"""
Bridge node that converts MoveIt FollowJointTrajectory actions 
to JointState messages for ESP32 micro-ROS
"""

import rclpy
from rclpy.node import Node
from rclpy.action import ActionServer
from control_msgs.action import FollowJointTrajectory
from sensor_msgs.msg import JointState
import time


class ActionToTopicBridge(Node):
    def __init__(self):
        super().__init__('action_to_topic_bridge')
        
        # Publisher to /joint_states (standard ROS2 topic)
        self.joint_state_pub = self.create_publisher(
            JointState,
            '/joint_states',
            10
        )
        
        # Action servers for both controller groups
        self._arm_action_server = ActionServer(
            self,
            FollowJointTrajectory,
            '/arm_group_controller/follow_joint_trajectory',
            self.execute_callback
        )
        
        self._hand_action_server = ActionServer(
            self,
            FollowJointTrajectory,
            '/hand_group_controller/follow_joint_trajectory',
            self.execute_callback
        )
        
        self.get_logger().info('🚀 Action-to-JointState Bridge started')
        self.get_logger().info('📡 Arm group: /arm_group_controller/follow_joint_trajectory')
        self.get_logger().info('📡 Hand group: /hand_group_controller/follow_joint_trajectory')
        self.get_logger().info('📤 Publishing to: /joint_states (goal positions only)')

    async def execute_callback(self, goal_handle):
        self.get_logger().info('🎯 Received trajectory goal from MoveIt')
        
        # Extract trajectory from goal
        trajectory = goal_handle.request.trajectory
        
        # Convert last point to JointState (goal position only)
        if len(trajectory.points) > 0:
            joint_state = JointState()
            joint_state.header = trajectory.header
            joint_state.name = trajectory.joint_names
            
            # Extract goal positions from last trajectory point
            last_point = trajectory.points[-1]
            joint_state.position = list(last_point.positions)
            
            # Velocities and efforts (empty for position-only control)
            joint_state.velocity = []
            joint_state.effort = []
            
            # Publish to /joint_states
            self.joint_state_pub.publish(joint_state)
            joint_list = ', '.join(joint_state.name)
            self.get_logger().info(f'✅ Published goal to /joint_states: [{joint_list}]')
            
            # Wait for trajectory duration
            duration_sec = last_point.time_from_start.sec + last_point.time_from_start.nanosec * 1e-9
            self.get_logger().info(f'⏳ Waiting {duration_sec:.2f}s for execution...')
            time.sleep(duration_sec + 0.5)
        
        # Return success
        goal_handle.succeed()
        result = FollowJointTrajectory.Result()
        self.get_logger().info('✅ Trajectory execution completed')
        return result


def main(args=None):
    rclpy.init(args=args)
    bridge = ActionToTopicBridge()
    
    try:
        rclpy.spin(bridge)
    except KeyboardInterrupt:
        pass
    finally:
        bridge.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
