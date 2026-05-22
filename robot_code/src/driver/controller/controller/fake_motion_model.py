#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist
import math
import numpy as np

def get_quaternion_from_euler(roll, pitch, yaw):
    qx = np.sin(roll/2) * np.cos(pitch/2) * np.cos(yaw/2) - np.cos(roll/2) * np.sin(pitch/2) * np.sin(yaw/2)
    qy = np.cos(roll/2) * np.sin(pitch/2) * np.cos(yaw/2) + np.sin(roll/2) * np.cos(pitch/2) * np.sin(yaw/2)
    qz = np.cos(roll/2) * np.cos(pitch/2) * np.sin(yaw/2) - np.sin(roll/2) * np.sin(pitch/2) * np.cos(yaw/2)
    qw = np.cos(roll/2) * np.cos(pitch/2) * np.cos(yaw/2) + np.sin(roll/2) * np.sin(pitch/2) * np.sin(yaw/2)
    return [qx, qy, qz, qw]


# to switch between fake and real, change the motion_model.launch.py file to launch real or fake
class FakeMotionModel(Node):
    def __init__(self):
        super().__init__('fake_motion_model')
        
        # --- 1. CONFIGURATION ---
        self.declare_parameter('odom_frame_id', 'odom')
        self.declare_parameter('base_frame_id', 'base_footprint')
        
        # System Params
        self.declare_parameter('system.publish_rate', 50.0)
        
        # Kinematics Params
        self.declare_parameter('kinematics.effective_radius_multiplier', 1.0)
        self.declare_parameter('kinematics.effective_width_multiplier', 1.0)
        self.declare_parameter('kinematics.skid_factor', 1.0)
        
        # Noise Params (No more magic numbers!)
        self.declare_parameter('process_noise.alpha_1', 0.05)
        self.declare_parameter('process_noise.alpha_2', 0.05)
        self.declare_parameter('process_noise.min_variance', 1e-9)
        self.declare_parameter('process_noise.unused_dimension_variance', 1e-9)

        # Load values
        self.odom_frame_id = self.get_parameter('odom_frame_id').value
        self.base_frame_id = self.get_parameter('base_frame_id').value
        
        # System
        self.rate = self.get_parameter('system.publish_rate').value
        
        # Kinematics
        self.r_mult = self.get_parameter('kinematics.effective_radius_multiplier').value
        self.w_mult = self.get_parameter('kinematics.effective_width_multiplier').value
        self.skid_factor = self.get_parameter('kinematics.skid_factor').value
        
        # Noise Limits
        self.min_var = self.get_parameter('process_noise.min_variance').value
        self.unused_var = self.get_parameter('process_noise.unused_dimension_variance').value

        # --- 2. STATE ---
        self.x = 0.0
        self.y = 0.0
        self.th = 0.0
        self.linear_x = 0.0
        self.linear_y = 0.0 
        self.angular_z = 0.0
        self.last_time = self.get_clock().now()

        # --- 3. PUBS/SUBS ---
        self.odom_pub = self.create_publisher(Odometry, '/odom_rough', 10)
        self.create_subscription(Twist, '/controller/cmd_vel', self.cmd_vel_callback, 10)
        
        # Use the parameterized rate
        self.create_timer(1.0 / self.rate, self.update_loop)
        
        self.get_logger().info(f"Motion Model initialized. Rate: {self.rate}Hz")

    def cmd_vel_callback(self, msg):
        self.linear_x = msg.linear.x * self.r_mult
        self.linear_y = msg.linear.y * self.r_mult 
        self.angular_z = msg.angular.z * self.skid_factor

    def update_loop(self):
        current_time = self.get_clock().now()
        dt = (current_time - self.last_time).nanoseconds / 1e9
        self.last_time = current_time

        # 1. Dead Reckoning
        delta_x = (self.linear_x * math.cos(self.th) - self.linear_y * math.sin(self.th)) * dt
        delta_y = (self.linear_x * math.sin(self.th) + self.linear_y * math.cos(self.th)) * dt
        delta_th = self.angular_z * dt

        self.x += delta_x
        self.y += delta_y
        self.th += delta_th

        # 2. Dynamic Covariance Calculation
        # Reload alphas in case they change dynamically during optimization
        a1 = self.get_parameter('process_noise.alpha_1').value
        a2 = self.get_parameter('process_noise.alpha_2').value
        
        speed_lin = math.hypot(self.linear_x, self.linear_y)
        speed_ang = abs(self.angular_z)
        
        # Use parameterized floor variance
        var_pos = max(self.min_var, (a1 * speed_lin)**2)
        var_ang = max(self.min_var, (a2 * speed_ang)**2)

        # 3. Publish
        odom = Odometry()
        odom.header.stamp = current_time.to_msg()
        odom.header.frame_id = self.odom_frame_id
        odom.child_frame_id = self.base_frame_id

        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        q = get_quaternion_from_euler(0, 0, self.th)
        odom.pose.pose.orientation.x = q[0]
        odom.pose.pose.orientation.y = q[1]
        odom.pose.pose.orientation.z = q[2]
        odom.pose.pose.orientation.w = q[3]

        odom.twist.twist.linear.x = self.linear_x
        odom.twist.twist.linear.y = self.linear_y
        odom.twist.twist.angular.z = self.angular_z

        # Use parameterized variances
        odom.twist.covariance[0] = var_pos
        odom.twist.covariance[7] = var_pos
        odom.twist.covariance[35] = var_ang
        
        # Use parameterized unused variance
        odom.twist.covariance[14] = self.unused_var # Z
        odom.twist.covariance[21] = self.unused_var # Roll
        odom.twist.covariance[28] = self.unused_var # Pitch

        self.odom_pub.publish(odom)

def main(args=None):
    rclpy.init(args=args)
    node = FakeMotionModel()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()