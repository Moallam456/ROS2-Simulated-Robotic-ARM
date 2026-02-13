#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from rclpy.qos import QoSProfile, ReliabilityPolicy

class JointStateRelay(Node):
    def __init__(self):
        super().__init__('joint_state_relay')
        
        # FIX: Use reliable QoS with larger buffer
        qos = QoSProfile(
            depth=100,
            reliability=ReliabilityPolicy.RELIABLE
        )
        
        # Publishers with improved QoS
        self.arm_pub = self.create_publisher(
            JointTrajectory, 
            '/arm_group_controller/joint_trajectory', 
            qos
        )
        self.hand_pub = self.create_publisher(
            JointTrajectory, 
            '/hand_group_controller/joint_trajectory', 
            qos
        )
        
        # Subscribe to GUI
        self.subscription = self.create_subscription(
            JointState, 
            '/joint_states', 
            self.callback, 
            10
        )
        
        self.get_logger().info("Relay node started with reliable QoS")
        
    def callback(self, msg):
        # FIX: Add error handling
        try:
            # Arm joints (J1-J5)
            arm_traj = JointTrajectory()
            arm_traj.joint_names = ['joint_1', 'joint_2', 'joint_3', 'joint_4', 'joint_5']
            arm_point = JointTrajectoryPoint()
            
            # Get current positions for arm joints
            arm_positions = []
            for joint in arm_traj.joint_names:
                if joint in msg.name:
                    idx = msg.name.index(joint)
                    arm_positions.append(float(msg.position[idx]))
                else:
                    arm_positions.append(0.0)
            
            arm_point.positions = arm_positions
            arm_point.time_from_start.nanosec = 100000000  # 0.1 seconds
            arm_traj.points.append(arm_point)
            
            # FIX: Check if publisher is available before publishing
            if self.arm_pub.get_subscription_count() > 0:
                self.arm_pub.publish(arm_traj)
            
            # Hand joints (J7-J14)  
            hand_traj = JointTrajectory()
            hand_traj.joint_names = ['joint_7', 'joint_8', 'joint_9', 'joint_10', 'joint_11', 'joint_12', 'joint_13', 'joint_14']
            hand_point = JointTrajectoryPoint()
            
            # Get current positions for hand joints
            hand_positions = []
            for joint in hand_traj.joint_names:
                if joint in msg.name:
                    idx = msg.name.index(joint)
                    hand_positions.append(float(msg.position[idx]))
                else:
                    hand_positions.append(0.0)
            
            hand_point.positions = hand_positions
            hand_point.time_from_start.nanosec = 10000000  # 0.1 seconds
            hand_traj.points.append(hand_point)
            
            # FIX: Check if publisher is available before publishing
            if self.hand_pub.get_subscription_count() > 0:
                self.hand_pub.publish(hand_traj)
                
        except Exception as e:
            self.get_logger().error(f"Error in callback: {str(e)}")

def main():
    rclpy.init()
    node = JointStateRelay()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()