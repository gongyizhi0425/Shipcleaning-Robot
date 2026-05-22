#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
import math
import os
from ros_robot_controller_msgs.msg import MotorsState, SetPWMServoState, PWMServoState
from geometry_msgs.msg import Twist
from controller import tank

class MotorDriver(Node):
    def __init__(self):
        super().__init__('motor_driver')
        
        # Correction factors (Keeping your legacy logic for now)
        self.declare_parameter('linear_correction_factor', 1.00)
        self.declare_parameter('linear_correction_factor_tank', 1.00)
        self.declare_parameter('wheels.radius_physical', 0.025)
        self.declare_parameter('wheels.separation_physical', 0.15182)
        
        wheel_radius = self.get_parameter('wheels.radius_physical').value
        wheel_separation = self.get_parameter('wheels.separation_physical').value

        self.machine_type = os.environ.get('MACHINE_TYPE', 'MentorPi_Tank')
        self.tank = tank.TankChassis(wheel_separation=wheel_separation, wheel_diameter=wheel_radius*2)
        
        # 2. PUBLISHERS (Hardware Interface)
        self.motor_pub = self.create_publisher(MotorsState, 'ros_robot_controller/set_motor', 1)
        self.servo_state_pub = self.create_publisher(SetPWMServoState, 'ros_robot_controller/pwm_servo/set_state', 10)
        
        # 3. SUBSCRIBERS (Command Input)
        self.create_subscription(Twist, 'controller/cmd_vel', self.cmd_vel_callback, 1)
        # (Optional: Keep your app/acker callbacks if you use the mobile app)
        self.create_subscription(Twist, 'cmd_vel', self.app_cmd_vel_callback, 1)

        self.get_logger().info(f'Motor Driver Started. Machine: {self.machine_type}')

    def app_cmd_vel_callback(self, msg):
        # Limit speed for safety (Legacy logic)
        msg.linear.x = max(min(msg.linear.x, 0.2), -0.2)
        msg.linear.y = max(min(msg.linear.y, 0.2), -0.2)
        msg.angular.z = max(min(msg.angular.z, 0.5), -0.5)
        self.cmd_vel_callback(msg)

    def cmd_vel_callback(self, msg):
        # 1. Get raw commands
        vx = msg.linear.x
        vy = msg.linear.y
        wz = msg.angular.z
        
        # 2. Tank Logic Correction (Legacy)
        if self.machine_type == 'MentorPi_Tank':
            vy = 0.0 # Tanks can't strafe
        # 3. Calculate Motor Speeds (Inverse Kinematics)
        speeds = self.tank.set_velocity(vx, vy, wz)
        
        # 4. Send to Hardware
        self.motor_pub.publish(speeds)

def main():
    rclpy.init()
    node = MotorDriver()
    rclpy.spin(node)
    rclpy.shutdown()