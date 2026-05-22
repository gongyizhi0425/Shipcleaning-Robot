# Datei: pose_filter.py
import rclpy
from rclpy.node import Node
from tf2_msgs.msg import TFMessage
from geometry_msgs.msg import PoseWithCovarianceStamped

PARENT_FRAME = 'map'
CHILD_FRAME = 'wowbao'

class PoseFilter_viz(Node):
    def __init__(self):
        super().__init__('pose_filter_viz')
        # subscribe to TF messages coming from the simulator
        self.sub = self.create_subscription(TFMessage, '/world/default/pose/info', self.cb, 10)
        # publish PoseWithCovarianceStamped on /sim_pose
        self.pub = self.create_publisher(PoseWithCovarianceStamped, '/uwb_pose_viz', 10)

    def cb(self, msg: TFMessage):
        for t in msg.transforms:
            if t.child_frame_id == CHILD_FRAME:
                out = PoseWithCovarianceStamped()
                # set header stamp to current ROS time and frame_id to parent
                out.header.stamp = self.get_clock().now().to_msg()
                out.header.frame_id = PARENT_FRAME

                # map transform -> pose
                out.pose.pose.position.x = t.transform.translation.x
                out.pose.pose.position.y = t.transform.translation.y
                out.pose.pose.position.z = t.transform.translation.z
                out.pose.pose.orientation = t.transform.rotation

                # default covariance (all zeros). Adjust if you need realistic uncertainty.
                out.pose.covariance = [0.01, 0.0,  0.0,  0.0,  0.0,  0.0,
                                        0.0,  0.01, 0.0,  0.0,  0.0,  0.0,
                                        0.0,  0.0,  0.01, 0.0,  0.0,  0.0,
                                        0.0,  0.0,  0.0,  1e6,  0.0,  0.0,
                                        0.0,  0.0,  0.0,  0.0,  1e6,  0.0,
                                        0.0,  0.0,  0.0,  0.0,  0.0,  0.01]

                self.pub.publish(out)
                break


def main():
    rclpy.init()
    node = PoseFilter_viz()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
