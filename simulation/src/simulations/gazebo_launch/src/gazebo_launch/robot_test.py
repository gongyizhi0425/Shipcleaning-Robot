#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
import time

class RobotTester(Node):
    def __init__(self):
        super().__init__('robot_tester')
        self.publisher = self.create_publisher(Twist, '/controller/cmd_vel', 10)
        self.timer = None
        self.test_phase = 0
        self.start_time = None
        
    def publish_cmd_vel(self, linear_x, angular_z):
        msg = Twist()
        msg.linear.x = float(linear_x)
        msg.linear.y = 0.0
        msg.linear.z = 0.0
        msg.angular.x = 0.0
        msg.angular.y = 0.0
        msg.angular.z = float(angular_z)
        
        self.publisher.publish(msg)
        self.get_logger().info(f'Publishing cmd_vel: linear.x={linear_x} m/s, angular.z={angular_z} rad/s')
    
    def stop_robot(self):
        self.publish_cmd_vel(0.0, 0.0)
        self.get_logger().info('Stopping robot')
    
    def run_test_sequence(self):
        if self.start_time is None:
            self.start_time = self.get_clock().now()
        
        current_time = (self.get_clock().now() - self.start_time).nanoseconds / 1e9
        
        # Annahmen für die Berechnung der Zeiten:
        # - Geradeaus mit 0.2 m/s → 2m in 10 Sekunden
        # - Drehung mit 0.3 rad/s → 90° (1.57 rad) in 5.23 Sekunden
        
        if current_time < 5.0:  # Phase 1: 2m vorwärts (10 Sekunden bei 0.2 m/s)
            if self.test_phase != 1:
                self.get_logger().info('Phase 1: 2m vorwärts fahren (10s)')
                self.test_phase = 1
            self.publish_cmd_vel(0.2, 0.0)
            
        elif current_time < 10.23:  # Phase 2: 90° rechts drehen (5.23 Sekunden bei 0.3 rad/s)
            if self.test_phase != 2:
                self.get_logger().info('Phase 2: 90° rechts drehen (sehr langsam)')
                self.test_phase = 2
            self.publish_cmd_vel(0.0, -0.3)  # negativ für Rechtsdrehung
            
        elif current_time < 15.23:  # Phase 3: Nochmals 2m vorwärts (10 Sekunden)
            if self.test_phase != 3:
                self.get_logger().info('Phase 3: Nochmals 2m vorwärts fahren (10s)')
                self.test_phase = 3
            self.publish_cmd_vel(0.2, 0.0)
            
        elif current_time < 20.46:  # Phase 4: Nochmals 90° rechts drehen (5.23 Sekunden)
            if self.test_phase != 4:
                self.get_logger().info('Phase 4: Nochmals 90° rechts drehen (sehr langsam)')
                self.test_phase = 4
            self.publish_cmd_vel(0.0, -0.3)
            
        elif current_time < 25.46:  # Phase 5: Nochmals 2m vorwärts (10 Sekunden)
            if self.test_phase != 5:
                self.get_logger().info('Phase 5: Nochmals 2m vorwärts fahren (10s)')
                self.test_phase = 5
            self.publish_cmd_vel(0.2, 0.0)
            
        elif current_time < 30.69:  # Phase 6: Nochmals 90° rechts drehen (5.23 Sekunden)
            if self.test_phase != 6:
                self.get_logger().info('Phase 6: Nochmals 90° rechts drehen (sehr langsam)')
                self.test_phase = 6
            self.publish_cmd_vel(0.0, -0.3)
            
        elif current_time < 35.69:  # Phase 7: Letzte 2m vorwärts (10 Sekunden)
            if self.test_phase != 7:
                self.get_logger().info('Phase 7: Letzte 2m vorwärts fahren (10s)')
                self.test_phase = 7
            self.publish_cmd_vel(0.2, 0.0)
            
        else:  # Phase 8: Stopp
            if self.test_phase != 8:
                self.get_logger().info('Phase 8: Sequenz abgeschlossen - Roboter stoppen')
                self.test_phase = 8
            self.stop_robot()
            self.timer.cancel()
            self.get_logger().info('Testsequenz abgeschlossen!')
            # Node automatisch beenden nach 2 Sekunden
            self.create_timer(2.0, self.shutdown_node)
    
    def shutdown_node(self):
        self.get_logger().info('Shutting down...')
        raise KeyboardInterrupt  # Elegante Beendigung
    
    def start_test(self):
        self.get_logger().info('Starte Testsequenz: 2m vor → 90° rechts → 2m vor → 90° rechts → 2m vor → 90° rechts → 2m vor')
        self.get_logger().info('Drehgeschwindigkeit: 0.3 rad/s (sehr langsam)')
        self.start_time = self.get_clock().now()
        self.timer = self.create_timer(0.1, self.run_test_sequence)  # 10Hz

def main():
    rclpy.init()
    tester = RobotTester()
    
    try:
        tester.start_test()
        rclpy.spin(tester)
    except KeyboardInterrupt:
        tester.get_logger().info('Test beendet')
    finally:
        tester.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()