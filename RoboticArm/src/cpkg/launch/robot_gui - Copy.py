#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
import tkinter as tk
from threading import Thread

class CompleteRobotGUI(Node):
    def __init__(self):
        super().__init__('complete_robot_gui')
        
        # Publisher for joint states
        self.joint_pub = self.create_publisher(JointState, '/joint_states', 10)
        
        # GUI setup
        self.root = tk.Tk()
        self.root.title("Complete Robot Control")
        self.root.geometry("450x800")
        
        # Store joint values
        self.joint_values = {}
        
        # Create main frame with scrollbar
        main_frame = tk.Frame(self.root)
        main_frame.pack(fill='both', expand=True, padx=10, pady=10)
        
        # Canvas and scrollbar for many joints
        canvas = tk.Canvas(main_frame)
        scrollbar = tk.Scrollbar(main_frame, orient="vertical", command=canvas.yview)
        scrollable_frame = tk.Frame(canvas)
        
        scrollable_frame.bind(
            "<Configure>",
            lambda e: canvas.configure(scrollregion=canvas.bbox("all"))
        )
        
        canvas.create_window((0, 0), window=scrollable_frame, anchor="nw")
        canvas.configure(yscrollcommand=scrollbar.set)
        
        # ARM JOINTS SECTION
        arm_frame = tk.LabelFrame(scrollable_frame, text="ARM JOINTS", font=('Arial', 10, 'bold'), padx=10, pady=10)
        arm_frame.pack(fill='x', pady=10)
        
        arm_joints = [
            ("joint_1", "Base", 0.0, 3.14),
            ("joint_2", "Shoulder", 0.0, 3.14),
            ("joint_3", "Elbow", 0.0, 3.14),
            ("joint_4", "Wrist", 0.0, 3.14),
            ("joint_5", "End Effector", 0.0, 3.14)
        ]
        
        for joint_name, label, min_val, max_val in arm_joints:
            self.create_clean_slider(arm_frame, joint_name, label, min_val, max_val)
        
        # RIGHT GRIPPER SECTION
        right_gripper_frame = tk.LabelFrame(scrollable_frame, text="RIGHT GRIPPER", font=('Arial', 10, 'bold'), padx=10, pady=10)
        right_gripper_frame.pack(fill='x', pady=10)
        
        right_joints = [
            ("joint_7", "Right Base", 0.0, 1.57),
            ("joint_8", "Right Middle", 0.0, 1.57),
            ("joint_9", "Right Tip 1", 0.0, 1.57),
            ("joint_10", "Right Tip 2", 0.0, 1.57)
        ]
        
        for joint_name, label, min_val, max_val in right_joints:
            self.create_clean_slider(right_gripper_frame, joint_name, label, min_val, max_val)
        
        # LEFT GRIPPER SECTION
        left_gripper_frame = tk.LabelFrame(scrollable_frame, text="LEFT GRIPPER", font=('Arial', 10, 'bold'), padx=10, pady=10)
        left_gripper_frame.pack(fill='x', pady=10)
        
        left_joints = [
            ("joint_11", "Left Base", 0.0, 1.57),
            ("joint_12", "Left Middle", 0.0, 1.57),
            ("joint_13", "Left Tip 1", 0.0, 1.57),
            ("joint_14", "Left Tip 2", 0.0, 1.57)
        ]
        
        for joint_name, label, min_val, max_val in left_joints:
            self.create_clean_slider(left_gripper_frame, joint_name, label, min_val, max_val)
        
        # CONTROL BUTTONS
        button_frame = tk.Frame(scrollable_frame)
        button_frame.pack(fill='x', pady=20)
        
        tk.Button(button_frame, text="RESET ALL", command=self.reset_all, 
                 bg='lightcoral', font=('Arial', 10, 'bold')).pack(side=tk.LEFT, padx=5)
        tk.Button(button_frame, text="OPEN GRIPPER", command=self.open_gripper,
                 bg='lightgreen').pack(side=tk.LEFT, padx=5)
        tk.Button(button_frame, text="CLOSE GRIPPER", command=self.close_gripper,
                 bg='lightblue').pack(side=tk.LEFT, padx=5)
        
        # Status
        self.status_label = tk.Label(scrollable_frame, text="Ready - Moving all 13 joints", fg="green")
        self.status_label.pack(pady=10)
        
        # Pack canvas and scrollbar
        canvas.pack(side="left", fill="both", expand=True)
        scrollbar.pack(side="right", fill="y")
        
        # Timer to publish joint states
        self.timer = self.create_timer(0.1, self.publish_joint_states)

    def create_clean_slider(self, parent, joint_name, label, min_val, max_val):
        frame = tk.Frame(parent)
        frame.pack(fill='x', pady=5)
        
        # Label and current value
        label_frame = tk.Frame(frame)
        label_frame.pack(fill='x')
        
        tk.Label(label_frame, text=label, width=15, anchor='w').pack(side=tk.LEFT)
        value_label = tk.Label(label_frame, text="0.00", width=6, relief='sunken')
        value_label.pack(side=tk.RIGHT)
        
        # Slider
        def update_value(val):
            value = float(val)
            value_label.config(text=f"{value:.2f}")
            self.joint_values[joint_name] = value
        
        slider = tk.Scale(frame, from_=min_val, to=max_val, orient=tk.HORIZONTAL,
                         resolution=0.01, length=350, showvalue=False,
                         command=update_value)
        slider.set(0.0)
        slider.pack(fill='x')
        
        # Store initial value
        self.joint_values[joint_name] = 0.0

    def reset_all(self):
        """Reset all joints to zero"""
        for widget in self.root.winfo_children():
            if isinstance(widget, tk.Frame):
                self._reset_frame(widget)
        self.status_label.config(text="All joints reset to zero", fg="blue")

    def _reset_frame(self, frame):
        """Recursively reset sliders in a frame"""
        for child in frame.winfo_children():
            if isinstance(child, tk.Scale):
                child.set(0.0)
                # Update the value label
                parent = child.master
                for sibling in parent.winfo_children():
                    if isinstance(sibling, tk.Frame):
                        for label in sibling.winfo_children():
                            if isinstance(label, tk.Label) and label['text'] in ["0.00", "0.0"]:
                                label.config(text="0.00")
            elif isinstance(child, tk.Frame):
                self._reset_frame(child)
        
        # Update joint values
        for joint in self.joint_values:
            self.joint_values[joint] = 0.0

    def open_gripper(self):
        """Open gripper joints"""
        gripper_joints = ['joint_7', 'joint_8', 'joint_9', 'joint_10', 
                         'joint_11', 'joint_12', 'joint_13', 'joint_14']
        for joint in gripper_joints:
            self.joint_values[joint] = 0.0
        self.status_label.config(text="Gripper opened", fg="green")

    def close_gripper(self):
        """Close gripper joints"""
        gripper_joints = ['joint_7', 'joint_8', 'joint_9', 'joint_10', 
                         'joint_11', 'joint_12', 'joint_13', 'joint_14']
        for joint in gripper_joints:
            self.joint_values[joint] = 1.0
        self.status_label.config(text="Gripper closed", fg="orange")

    def publish_joint_states(self):
        try:
            joint_msg = JointState()
            joint_msg.header.stamp = self.get_clock().now().to_msg()
            joint_msg.header.frame_id = "world"
            
            # Add all joints in order
            joint_msg.name = list(self.joint_values.keys())
            joint_msg.position = [self.joint_values[name] for name in joint_msg.name]
            
            self.joint_pub.publish(joint_msg)
            
        except Exception as e:
            self.status_label.config(text=f"Error: {str(e)}", fg="red")

    def run(self):
        # Start ROS in separate thread
        ros_thread = Thread(target=lambda: rclpy.spin(self))
        ros_thread.daemon = True
        ros_thread.start()
        
        # Start GUI
        try:
            self.root.mainloop()
        finally:
            self.destroy_node()
            rclpy.shutdown()

def main():
    rclpy.init()
    gui = CompleteRobotGUI()
    gui.run()

if __name__ == '__main__':
    main()