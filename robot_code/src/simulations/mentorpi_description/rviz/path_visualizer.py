#!/usr/bin/env python3
import argparse
from collections import deque

import rclpy
from rclpy.node import Node

from nav_msgs.msg import Odometry, Path
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from visualization_msgs.msg import Marker


SUPPORTED_UWB_POSE_TYPES = {
    "geometry_msgs/msg/PoseStamped": PoseStamped,
    "geometry_msgs/msg/PoseWithCovarianceStamped": PoseWithCovarianceStamped,
    "nav_msgs/msg/Odometry": Odometry,
}


def pose_to_posestamped(msg):
    ps = PoseStamped()
    ps.header = msg.header

    if isinstance(msg, PoseStamped):
        ps.pose = msg.pose
    elif isinstance(msg, PoseWithCovarianceStamped):
        ps.pose = msg.pose.pose
    elif isinstance(msg, Odometry):
        ps.pose = msg.pose.pose
    else:
        raise TypeError("Unsupported uwb_pose_pose type")

    return ps


class PathVisualizer(Node):
    def __init__(self, odom_topic, uwb_pose_topic, maxlen=20000):
        super().__init__("path_visualizer")

        self.odom_topic = odom_topic
        self.uwb_pose_topic = uwb_pose_topic

        self.odom_poses = deque(maxlen=maxlen)
        self.uwb_pose_poses = deque(maxlen=maxlen)

        self.odom_path_pub = self.create_publisher(Path, "odom_path", 10)
        self.uwb_pose_path_pub = self.create_publisher(Path, "uwb_pose_path", 10)

        self.odom_marker_pub = self.create_publisher(Marker, "odom_marker", 10)
        self.uwb_pose_marker_pub = self.create_publisher(Marker, "uwb_pose_marker", 10)

        self.create_subscription(Odometry, odom_topic, self.on_odom, 50)

        # uwb_pose_pose type dynamisch ermitteln
        self.uwb_pose_sub = None
        self.uwb_pose_type_str = None
        self.type_timer = self.create_timer(0.5, self.try_create_uwb_pose_sub)

        self.publish_timer = self.create_timer(0.2, self.publish_all)

        self.last_odom_frame = None
        self.last_uwb_pose_frame = None

    def try_create_uwb_pose_sub(self):
        if self.uwb_pose_sub is not None:
            return

        topics = dict(self.get_topic_names_and_types())
        if self.uwb_pose_topic not in topics:
            return

        t = topics[self.uwb_pose_topic][0]
        if t not in SUPPORTED_UWB_POSE_TYPES:
            # Keine Warnung mehr ausgeben
            return

        msg_type = SUPPORTED_UWB_POSE_TYPES[t]
        self.uwb_pose_type_str = t
        self.uwb_pose_sub = self.create_subscription(msg_type, self.uwb_pose_topic, self.on_uwb_pose, 50)
        # Keine Info-Ausgabe mehr

    def on_odom(self, msg: Odometry):
        ps = pose_to_posestamped(msg)

        # Frame merken/fixen falls leer
        if ps.header.frame_id:
            self.last_odom_frame = ps.header.frame_id
        elif self.last_odom_frame:
            ps.header.frame_id = self.last_odom_frame

        self.odom_poses.append(ps)

    def on_uwb_pose(self, msg):
        ps = pose_to_posestamped(msg)

        if ps.header.frame_id:
            self.last_uwb_pose_frame = ps.header.frame_id
        elif self.last_uwb_pose_frame:
            ps.header.frame_id = self.last_uwb_pose_frame

        self.uwb_pose_poses.append(ps)

    def _make_path(self, poses_deque, fallback_frame):
        path = Path()
        if not poses_deque:
            return None

        # Frame aus letzter Pose nehmen (oder fallback)
        frame_id = poses_deque[-1].header.frame_id or fallback_frame or "map"
        now = self.get_clock().now().to_msg()

        path.header.stamp = now
        path.header.frame_id = frame_id

        # RViz mag konsistente Headers in poses:
        poses = []
        for p in poses_deque:
            p2 = PoseStamped()
            p2.header = p.header
            p2.header.frame_id = frame_id
            p2.header.stamp = now
            p2.pose = p.pose
            poses.append(p2)

        path.poses = poses
        return path

    def _make_marker(self, header, ns, mtype, points, color_rgba, scale_xyz):
        m = Marker()
        m.header = header
        m.ns = ns
        m.id = 0
        m.type = mtype
        m.action = Marker.ADD
        m.pose.orientation.w = 1.0

        m.scale.x, m.scale.y, m.scale.z = scale_xyz

        # WICHTIG: Farbe setzen, sonst unsichtbar
        m.color.r, m.color.g, m.color.b, m.color.a = color_rgba

        m.points = points
        return m

    def publish_all(self):
        now = self.get_clock().now().to_msg()

        # --- ODOM: Path + LINE_STRIP ---
        if self.odom_poses:
            path = self._make_path(self.odom_poses, self.last_odom_frame)
            self.odom_path_pub.publish(path)

            line_points = [p.pose.position for p in self.odom_poses]
            odom_marker = self._make_marker(
                header=path.header,
                ns="odom_track",
                mtype=Marker.LINE_STRIP,
                points=line_points,
                color_rgba=(1.0, 0.6, 0.0, 1.0),   # orange, sichtbar
                scale_xyz=(0.06, 0.0, 0.0)        # nur x für Linienbreite relevant
            )
            self.odom_marker_pub.publish(odom_marker)

        # --- uwb_pose: Path + SPHERE_LIST ---
        if self.uwb_pose_poses:
            path = self._make_path(self.uwb_pose_poses, self.last_uwb_pose_frame)
            self.uwb_pose_path_pub.publish(path)

            sphere_points = [p.pose.position for p in self.uwb_pose_poses]
            uwb_pose_marker = self._make_marker(
                header=path.header,
                ns="uwb_pose_track",
                mtype=Marker.SPHERE_LIST,
                points=sphere_points,
                color_rgba=(0.0, 0.7, 1.0, 1.0),  # blau, sichtbar
                scale_xyz=(0.06, 0.06, 0.06)
            )
            self.uwb_pose_marker_pub.publish(uwb_pose_marker)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--odom_topic", default="/odometry/filtered")
    parser.add_argument("--uwb_pose_topic", default="/uwb_pose_viz")
    args = parser.parse_args()

    rclpy.init()
    node = PathVisualizer(args.odom_topic, args.uwb_pose_topic)
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()

