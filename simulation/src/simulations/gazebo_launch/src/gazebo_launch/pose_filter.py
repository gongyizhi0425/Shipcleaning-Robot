# Datei: pose_filter.py
import rclpy
from rclpy.node import Node
from tf2_msgs.msg import TFMessage
from geometry_msgs.msg import PoseWithCovarianceStamped
from std_msgs.msg import Bool

PARENT_FRAME = 'map'
CHILD_FRAME = 'wowbao'

class PoseFilter(Node):
    def __init__(self):
        super().__init__('pose_filter')
        self.sub = self.create_subscription(TFMessage, '/world/default/pose/info', self.cb, 10)
        self.bool_sub = self.create_subscription(Bool, '/HIL_uwb_pose', self.bool_cb, 10)
        self.pub = self.create_publisher(PoseWithCovarianceStamped, '/uwb_pose', 10)
        self.publish_enabled = True

    def bool_cb(self, msg):
        self.publish_enabled = msg.data

    def cb(self, msg: TFMessage):
        if not self.publish_enabled:
            return
            
        for t in msg.transforms:
            if t.child_frame_id == CHILD_FRAME:
                out = PoseWithCovarianceStamped()
                out.header.stamp = self.get_clock().now().to_msg()
                out.header.frame_id = PARENT_FRAME
                out.pose.pose.position.x = t.transform.translation.x
                out.pose.pose.position.y = t.transform.translation.y
                out.pose.pose.position.z = t.transform.translation.z
                out.pose.pose.orientation = t.transform.rotation
                out.pose.covariance = [0.0, 0.0,  0.0,  0.0,  0.0,  0.0,
                                        0.0,  0.0, 0.0,  0.0,  0.0,  0.0,
                                        0.0,  0.0,  0.0, 0.0,  0.0,  0.0,
                                        0.0,  0.0,  0.0,  0.0,  0.0,  0.0,
                                        0.0,  0.0,  0.0,  0.0,  0.0,  0.0,
                                        0.0,  0.0,  0.0,  0.0,  0.0,  0.0]
                self.pub.publish(out)
                break

def main():
    rclpy.init()
    node = PoseFilter()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()