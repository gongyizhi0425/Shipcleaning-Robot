#!/usr/bin/env python3
# encoding: utf-8
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
import tf_transformations
import math

class AutoInitPose(Node):
    def __init__(self, name):
        super().__init__(name)
        self.get_logger().info('AutoInitPose Node gestartet')

        # Abonnements
        self.sub_uwb = self.create_subscription(Odometry, '/uwb_pose', self.uwb_callback, 10)  # UWB-Position und -Yaw

        # Publisher für initiale Pose
        self.pub_initial = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)

        # Speicher für Daten
        self.uwb_pos = None   # (x, y) in map frame
        self.uwb_yaw = None

        # Timer für periodische Checks
        self.create_timer(1.0, self.check_and_publish)

    def uwb_callback(self, msg):
        # UWB-Position und -Orientation
        self.uwb_pos = (msg.pose.pose.position.x, msg.pose.pose.position.y)
        # Yaw aus UWB-Quaternion extrahieren
        quat = msg.pose.pose.orientation
        euler = tf_transformations.euler_from_quaternion([
            quat.x, quat.y, quat.z, quat.w
        ])
        self.uwb_yaw = euler[2]  # Yaw ist Index 2
        self.get_logger().info(f'UWB empfangen: Pos {self.uwb_pos}, Yaw {math.degrees(self.uwb_yaw)}°')

    def check_and_publish(self):
        if self.uwb_pos and self.uwb_yaw is not None:
            # Erstelle Pose-Nachricht mit UWB-Position und -Yaw
            pose_msg = PoseWithCovarianceStamped()
            pose_msg.header.stamp = self.get_clock().now().to_msg()
            pose_msg.header.frame_id = 'map'
            pose_msg.pose.pose.position.x = self.uwb_pos[0]
            pose_msg.pose.pose.position.y = self.uwb_pos[1]
            pose_msg.pose.pose.position.z = 0.0

            # Quaternion aus UWB-Yaw
            quat = tf_transformations.quaternion_from_euler(0.0, 0.0, self.uwb_yaw)
            pose_msg.pose.pose.orientation.x = quat[0]
            pose_msg.pose.pose.orientation.y = quat[1]
            pose_msg.pose.pose.orientation.z = quat[2]
            pose_msg.pose.pose.orientation.w = quat[3]

            # Kovarianz (hohe Unsicherheit für initiale Pose)
            pose_msg.pose.covariance = [0.1, 0.0, 0.0, 0.0, 0.0, 0.0,
                                        0.0, 0.1, 0.0, 0.0, 0.0, 0.0,
                                        0.0, 0.0, 0.1, 0.0, 0.0, 0.0,
                                        0.0, 0.0, 0.0, 0.1, 0.0, 0.0,
                                        0.0, 0.0, 0.0, 0.0, 0.1, 0.0,
                                        0.0, 0.0, 0.0, 0.0, 0.0, 0.1]

            self.pub_initial.publish(pose_msg)
            self.get_logger().info('Initiale Pose mit UWB-Yaw publiziert!')
            # Optional: Timer stoppen
            # self.destroy_timer(self.timer)

def main():
    rclpy.init()
    node = AutoInitPose('auto_init_pose')
    rclpy.spin(node)
    rclpy.shutdown()

if __name__ == "__main__":
    main()</content>
<parameter name="filePath">/root/ros2_ws/src/driver/controller/controller/auto_init_pose.py