#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from ros_robot_controller_msgs.msg import MotorsState, MotorState
from geometry_msgs.msg import Twist

class MotorToDiffDriveConverter(Node):
    def __init__(self):
        super().__init__('motor_to_diff_drive_converter')
        
        # Parameter für Differential-Antrieb
        self.declare_parameters(
            namespace='',
            parameters=[
                ('wheel_radius', 0.0155/2),
                ('wheel_separation', 0.197),
                ('gear_ratio', 1.0)
            ]
        )
        
        self.wheel_radius = self.get_parameter('wheel_radius').value
        self.wheel_separation = self.get_parameter('wheel_separation').value
        self.gear_ratio = self.get_parameter('gear_ratio').value
        
        # Subscription für Motor-Daten
        self.motor_sub = self.create_subscription(
            MotorsState,
            '/ros_robot_controller/set_motor',  # Topic anpassen falls nötig
            self.motor_callback,
            10
        )
        
        # Publisher für cmd_vel
        self.cmd_vel_sim_pub = self.create_publisher(
            Twist,
            '/cmd_vel_sim',
            10
        )
        
        self.get_logger().info('Motor edge node started')
    
    def motor_callback(self, msg):
        # Motor-Daten extrahieren (IDs anpassen!)
        left_rps = 0.0
        right_rps = 0.0
        
        for motor in msg.data:
            if motor.id == 3:  # Linker Motor
                left_rps = - motor.rps
            elif motor.id == 1:  # Rechter Motor
                right_rps = motor.rps
        
        # RPS zu linearen Geschwindigkeiten (m/s)
        left_linear_vel = left_rps * (2 * 3.14159) * self.wheel_radius * self.gear_ratio
        right_linear_vel = right_rps * (2 * 3.14159) * self.wheel_radius * self.gear_ratio
        
        # Differential-Antrieb Berechnung
        linear_vel = -(left_linear_vel + right_linear_vel) / 2.0
        angular_vel = -(right_linear_vel - left_linear_vel) / self.wheel_separation
        
        # Twist-Nachricht erstellen
        twist_msg = Twist()
        twist_msg.linear.x = linear_vel
        twist_msg.angular.z = angular_vel
        
        # Publishen
        self.cmd_vel_sim_pub.publish(twist_msg)
        
        self.get_logger().debug(
            f'Motors: L={left_rps:.2f} R={right_rps:.2f} RPS -> '
            f'Twist: linear={linear_vel:.2f} angular={angular_vel:.2f}'
        )

def main():
    rclpy.init()
    node = MotorToDiffDriveConverter()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()