#!/usr/bin/env python3
# correct IMU message timestamps and set covariance matrices

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu

class IMUTimeCorrector(Node):
    def __init__(self):
        super().__init__('imu_time_corrector')
        
        # Subscriber für originale IMU-Daten
        self.subscription = self.create_subscription(
            Imu,
            '/imu_raw_sim_time',  # Eingangs-Topic
            self.imu_callback,
            10
        )
        
        # Publisher für korrigierte IMU-Daten
        self.publisher = self.create_publisher(
            Imu, 
            '/ros_robot_controller/imu_raw',  # Ausgangs-Topic
            10
        )
        
        # Kovarianz-Matrizen - HIER KANNST DU DIE WERTE VERÄNDERN
        # Orientierungs-Kovarianz (3x3 Matrix, zeilenweise als Array)
        self.orientation_covariance = [
            0.0001, 0.0, 0.0,   # x-Varianz, xy-Kovarianz, xz-Kovarianz
            0.0, 0.0001, 0.0,   # yx-Kovarianz, y-Varianz, yz-Kovarianz
            0.0, 0.0, 0.0001    # zx-Kovarianz, zy-Kovarianz, z-Varianz
        ]
        
        # Winkelgeschwindigkeits-Kovarianz
        self.angular_velocity_covariance = [
            0.0001, 0.0, 0.0,
            0.0, 0.0001, 0.0,
            0.0, 0.0, 0.0001
        ]
        
        # Lineare Beschleunigungs-Kovarianz
        self.linear_acceleration_covariance = [
            0.00004, 0.0, 0.0,  
            0.0, 0.00004, 0.0,
            0.0, 0.0, 0.00004
        ]

        # Values from robot code:
        # msg.orientation_covariance = [0.01, 0.0, 0.0,
        #                                 0.0, 0.01, 0.0,
        #                                 0.0, 0.0, 0.01]
        # msg.angular_velocity_covariance = [0.01, 0.0, 0.0,
        #                                     0.0, 0.01, 0.0,
        #                                     0.0, 0.0, 0.01]
        # msg.linear_acceleration_covariance = [0.0004, 0.0, 0.0,
        #                                         0.0, 0.0004, 0.0,
        #                                         0.0, 0.0, 0.004]
    
        self.get_logger().info('IMU Time Corrector mit Kovarianz-Anpassung gestartet')

    def imu_callback(self, msg):
        # Nachricht kopieren
        corrected_msg = msg
        
        # Systemzeit setzen
        current_time = self.get_clock().now()
        corrected_msg.header.stamp = current_time.to_msg()
        
        # Kovarianz-Matrizen setzen - HIER WERDEN DIE WERTE ÜBERNOMMEN
        corrected_msg.orientation_covariance = self.orientation_covariance
        corrected_msg.angular_velocity_covariance = self.angular_velocity_covariance
        corrected_msg.linear_acceleration_covariance = self.linear_acceleration_covariance
        
        # Korrigierte Nachricht publizieren
        self.publisher.publish(corrected_msg)
        
        # Optional: Log-Ausgabe zur Bestätigung (kann auskommentiert werden)
        self.get_logger().debug('IMU-Daten mit aktualisierter Kovarianz publiziert')

def main():
    rclpy.init()
    node = IMUTimeCorrector()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()