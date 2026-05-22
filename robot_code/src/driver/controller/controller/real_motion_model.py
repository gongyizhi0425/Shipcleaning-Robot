#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState
import math
import numpy as np

def get_quaternion_from_euler(roll, pitch, yaw):
    qx = np.sin(roll/2) * np.cos(pitch/2) * np.cos(yaw/2) - np.cos(roll/2) * np.sin(pitch/2) * np.sin(yaw/2)
    qy = np.cos(roll/2) * np.sin(pitch/2) * np.cos(yaw/2) + np.sin(roll/2) * np.cos(pitch/2) * np.sin(yaw/2)
    qz = np.cos(roll/2) * np.cos(pitch/2) * np.sin(yaw/2) - np.sin(roll/2) * np.sin(pitch/2) * np.cos(yaw/2)
    qw = np.cos(roll/2) * np.cos(pitch/2) * np.cos(yaw/2) + np.sin(roll/2) * np.sin(pitch/2) * np.sin(yaw/2)
    return [qx, qy, qz, qw]

class RealMotionModel(Node):
    def __init__(self):
        super().__init__('real_motion_model')
        
        # --- 1. CONFIGURATION ---
        self.declare_parameter('odom_frame_id', 'odom')
        self.declare_parameter('base_frame_id', 'base_footprint')
        self.declare_parameter('system.publish_rate', 50.0)
        
        # Physical Constants (Matches physical_static.yaml structure)
        self.declare_parameter('wheels.radius_physical', 0.025)     
        self.declare_parameter('wheels.separation_physical', 0.15182) 
        
        # Kinematics Params
        self.declare_parameter('kinematics.effective_radius_multiplier', 1.0)
        self.declare_parameter('kinematics.effective_width_multiplier', 1.0)
        self.declare_parameter('kinematics.skid_factor', 1.0)
        
        # Noise Params
        self.declare_parameter('process_noise.alpha_1', 0.05)
        self.declare_parameter('process_noise.alpha_2', 0.05)
        self.declare_parameter('process_noise.min_variance', 1e-9)
        self.declare_parameter('process_noise.unused_dimension_variance', 1e-9)

        # Load Parameters
        self.odom_frame_id = self.get_parameter('odom_frame_id').value
        self.base_frame_id = self.get_parameter('base_frame_id').value
        self.rate = self.get_parameter('system.publish_rate').value
        
        # CRITICAL: Use correct parameter names from YAML
        r_phys = self.get_parameter('wheels.radius_physical').value
        w_phys = self.get_parameter('wheels.separation_physical').value
        
        # Calculate EFFECTIVE geometry
        self.r_eff = r_phys * self.get_parameter('kinematics.effective_radius_multiplier').value
        self.w_eff = w_phys * self.get_parameter('kinematics.effective_width_multiplier').value
        self.skid_factor = self.get_parameter('kinematics.skid_factor').value

        self.min_var = self.get_parameter('process_noise.min_variance').value
        self.unused_var = self.get_parameter('process_noise.unused_dimension_variance').value

        # --- 2. STATE ---
        # self.x = 0.0
        # self.y = 0.0
        # self.th = 0.0
        self.last_time = self.get_clock().now()
        
        # Wheel speeds (rad/s)
        self.wl = 0.0
        self.wr = 0.0
        self.first_msg_received = False
        
        # --- 3. COMMUNICATION ---
        self.odom_pub = self.create_publisher(Odometry, '/odom_rough', 10)
        self.create_subscription(JointState, '/joint_states', self.joint_state_callback, 10)
        self.create_timer(1.0 / self.rate, self.update_loop)
        
        self.get_logger().info(f"REAL Motion Model Started. Listening for: wheel3_joint, wheel1_joint")

    def joint_state_callback(self, msg):
        try:
            # CRITICAL FIX: Use your actual joint names!
            # Assuming 'wheel1_joint' is Left-Back (Left) and 'wheel3_joint' is Right-Back (Right)
            idx_l = msg.name.index('wheel1_joint')
            idx_r = msg.name.index('wheel3_joint')
            
            #correct for negative left wheel encoder signal multiply by -1
            self.wl = -1 * msg.velocity[idx_l]   
            self.wr = msg.velocity[idx_r]
            
            if not self.first_msg_received:
                self.get_logger().info(f"First encoder data received! Left: {self.wl:.2f}, Right: {self.wr:.2f}")
                self.first_msg_received = True
                
        except ValueError:
            # This happens if the message doesn't contain the specific joints we need
            # We print once per second (throttled) to avoid log spam but alert you
            self.get_logger().warn("Joint names 'wheel3_joint'/'wheel1_joint' not found in message!", throttle_duration_sec=2.0)
        except IndexError:
            pass

    def update_loop(self):
        current_time = self.get_clock().now()
        dt = (current_time - self.last_time).nanoseconds / 1e9
        self.last_time = current_time

        # --- 1. KINEMATICS ---
        vl = self.wl * self.r_eff
        vr = self.wr * self.r_eff

        # Average of wheels
        v_linear = (vr + vl) / 2.0
        
        # Diff of wheels (with skid correction)
        # Note: If 'lb' is left and 'rb' is right, positive rotation usually moves forward.
        # Standard ROS: Left is usually positive-y in base_link. 
        # Turning Left = Right moves faster than Left.
        v_angular = ((vr - vl) / self.w_eff) * self.skid_factor


        #NO NEED, EKF DOES INTEGRATION
        # # --- 2. INTEGRATION ---
        # delta_x = (v_linear * math.cos(self.th)) * dt
        # delta_y = (v_linear * math.sin(self.th)) * dt
        # delta_th = v_angular * dt

        # self.x += delta_x
        # self.y += delta_y
        # self.th += delta_th

        # --- 3. COVARIANCE ---
        a1 = self.get_parameter('process_noise.alpha_1').value
        a2 = self.get_parameter('process_noise.alpha_2').value
        
        speed_lin = abs(v_linear)
        speed_ang = abs(v_angular)
        
        var_pos = max(self.min_var, (a1 * speed_lin)**2)
        var_ang = max(self.min_var, (a2 * speed_ang)**2)

        # --- 4. PUBLISH ---
        odom = Odometry()
        odom.header.stamp = current_time.to_msg()
        odom.header.frame_id = self.odom_frame_id
        odom.child_frame_id = self.base_frame_id

        # odom.pose.pose.position.x = self.x
        # odom.pose.pose.position.y = self.y
        # q = get_quaternion_from_euler(0, 0, self.th)
        # odom.pose.pose.orientation.x = q[0]
        # odom.pose.pose.orientation.y = q[1]
        # odom.pose.pose.orientation.z = q[2]
        # odom.pose.pose.orientation.w = q[3]

        odom.twist.twist.linear.x = v_linear
        odom.twist.twist.angular.z = v_angular

        odom.twist.covariance[0] = var_pos
        odom.twist.covariance[7] = var_pos
        odom.twist.covariance[35] = var_ang
        odom.twist.covariance[14] = self.unused_var
        odom.twist.covariance[21] = self.unused_var
        odom.twist.covariance[28] = self.unused_var

        self.odom_pub.publish(odom)

def main(args=None):
    rclpy.init(args=args)
    node = RealMotionModel()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()