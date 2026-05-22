#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool
import time

class UwbPoseDisabler(Node):
    def __init__(self):
        super().__init__('uwb_pose_disabler')
        self.publisher_ = self.create_publisher(Bool, '/HIL_uwb_pose', 10)
        self.timer = self.create_timer(0.5, self.timer_callback)  # 2 Hz
        self.msg = Bool()
        self.msg.data = False
        self.get_logger().info('UWB Pose Disabler Node started. Publishing data: false on /HIL_uwb_pose')

    def timer_callback(self):
        self.publisher_.publish(self.msg)
        self.get_logger().debug('Published data: false on /HIL_uwb_pose')

def main(args=None):
    rclpy.init(args=args)
    node = UwbPoseDisabler()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
