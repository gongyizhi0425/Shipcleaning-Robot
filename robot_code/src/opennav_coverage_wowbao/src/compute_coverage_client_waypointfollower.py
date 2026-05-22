#!/usr/bin/env python3
import os, math, yaml, rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSDurabilityPolicy, QoSHistoryPolicy
from rclpy.action import ActionClient
from nav_msgs.msg import Path
from visualization_msgs.msg import Marker
from geometry_msgs.msg import Point, PoseStamped, Quaternion
from std_msgs.msg import Header
from nav2_msgs.action import FollowWaypoints
from opennav_coverage_msgs.action import ComputeCoveragePath
from opennav_coverage_msgs.msg import Coordinates, Coordinate

def get_env_bool(name, default):
    v = os.environ.get(name, str(default)).lower()
    return v in ('1','true','yes','on')

def yaw_to_quat(yaw: float) -> Quaternion:
    q = Quaternion()
    q.z = math.sin(yaw*0.5)
    q.w = math.cos(yaw*0.5)
    return q

class WowbaoCoverageNode(Node):
    def __init__(self):
        super().__init__('wowbao_coverage_node')

        # ---- Konfiguration aus ENV ----
        self.compute      = get_env_bool('COMPUTE', True)
        self.auto_follow  = get_env_bool('AUTO_FOLLOW', True)
        self.repub_hz     = float(os.environ.get('REPUBLISH_HZ', '2.0'))
        self.yaml_in      = os.environ.get('FCPP_INPUT',  '/root/ros2_ws/src/maps/fcpp.yaml')
        self.yaml_out     = os.environ.get('FCPP_OUTPUT', '/root/ros2_ws/src/maps/fcpp.yaml')
        self.frame_id     = os.environ.get('FRAME_ID',    'map')
        self.swath_angle  = float(os.environ.get('SWATH_ANGLE', '0.0'))
        self.headland_en  = get_env_bool('HEADLAND', False)
        self.headland_w   = float(os.environ.get('HEADLAND_WIDTH', '0.25'))

        # Polygon-Rechteck: "xmin,ymin,xmax,ymax"
        rect_str = os.environ.get('POLY_RECT', '-1.25,-1.25,1.25,1.25')
        xmin,ymin,xmax,ymax = [float(s) for s in rect_str.split(',')]
        self.polygon = [(xmin,ymin),(xmax,ymin),(xmax,ymax),(xmin,ymax),(xmin,ymin)]  # geschlossen, CCW

        # QoS: Transient Local -> RViz sieht immer den letzten Stand
        qos = QoSProfile(depth=1)
        qos.reliability = QoSReliabilityPolicy.RELIABLE
        qos.durability  = QoSDurabilityPolicy.TRANSIENT_LOCAL
        qos.history     = QoSHistoryPolicy.KEEP_LAST

        self.path_pub  = self.create_publisher(Path,  '/coverage_path',  qos)
        self.swath_pub = self.create_publisher(Marker,'/coverage_swaths', qos)

        # Action Clients
        self.wp_client  = ActionClient(self, FollowWaypoints, '/follow_waypoints')
        self.cc_client  = ActionClient(self, ComputeCoveragePath, '/compute_coverage_path')

        # Ablauf
        if self.compute:
            self._compute_then_publish()
        else:
            self._load_publish_and_follow(self.yaml_in)

        # regelmäßiges Republishing für RViz
        period = 1.0/max(self.repub_hz, 0.1)
        self.timer = self.create_timer(period, self._republish)

        self.get_logger().info(f'CONFIG  compute={self.compute} auto_follow={self.auto_follow} '
                               f'input={self.yaml_in} output={self.yaml_out} frame={self.frame_id}')
        self.get_logger().info(f'POLY_RECT={rect_str}, swath_angle={self.swath_angle}, '
                               f'headland={self.headland_en} width={self.headland_w}')

        self._last_path = None
        self._last_marker = None

    # ---------- Compute-Coverage ----------

    def _compute_then_publish(self):
        self.get_logger().info('Waiting for /compute_coverage_path...')
        self.cc_client.wait_for_server()

        goal = ComputeCoveragePath.Goal()
        goal.generate_headland = self.headland_en
        goal.generate_route = True
        goal.generate_path = True
        goal.use_gml_file = False
        goal.frame_id = self.frame_id
        goal.swath_mode.mode = 'SET_ANGLE'
        goal.swath_mode.best_angle = float(self.swath_angle)
        if self.headland_en:
            goal.headland_mode.width = float(self.headland_w)

        poly = Coordinates()
        for x,y in self.polygon:
            c = Coordinate(); c.axis1 = x; c.axis2 = y
            poly.coordinates.append(c)
        goal.polygons.append(poly)

        self.get_logger().info('Sending ComputeCoveragePath goal...')
        self.cc_client.send_goal_async(goal).add_done_callback(self._on_cc_send)

    def _on_cc_send(self, fut):
        handle = fut.result()
        if not handle.accepted:
            self.get_logger().error('Compute goal rejected')
            return
        self.get_logger().info('Compute goal accepted; waiting for result...')
        handle.get_result_async().add_done_callback(self._on_cc_result)

    def _on_cc_result(self, fut):
        res = fut.result().result

        # Path bauen (Frame absichern)
        path = res.nav_path
        if not path.header.frame_id:
            path.header.frame_id = self.frame_id
        for ps in path.poses:
            if not ps.header.frame_id:
                ps.header.frame_id = path.header.frame_id

        # Marker aus Swaths
        m = Marker()
        m.header.frame_id = res.coverage_path.header.frame_id or path.header.frame_id or self.frame_id
        m.ns = 'swaths'; m.id = 1; m.type = Marker.LINE_LIST; m.scale.x = 0.02
        m.color.r = 1.0; m.color.g = 1.0; m.color.b = 1.0; m.color.a = 1.0
        for s in res.coverage_path.swaths:
            p1, p2 = Point(), Point()
            p1.x, p1.y = float(s.start.x), float(s.start.y)
            p2.x, p2.y = float(s.end.x),   float(s.end.y)
            m.points += [p1, p2]

        # Publish & merken
        self.path_pub.publish(path)
        self.swath_pub.publish(m)
        self._last_path, self._last_marker = path, m

        # YAML schreiben
        os.makedirs(os.path.dirname(self.yaml_out), exist_ok=True)
        data = {
            'frame_id': path.header.frame_id,
            'poses': [{'x': float(ps.pose.position.x), 'y': float(ps.pose.position.y)} for ps in path.poses],
            'swaths': [{'start': {'x': float(s.start.x), 'y': float(s.start.y)},
                        'end':   {'x': float(s.end.x),   'y': float(s.end.y)}} for s in res.coverage_path.swaths]
        }
        with open(self.yaml_out, 'w') as f:
            yaml.safe_dump(data, f)
        self.get_logger().info(f'Wrote result to {self.yaml_out} (poses={len(path.poses)})')

        # optional folgen
        if self.auto_follow and len(path.poses) > 0:
            self._start_follow_waypoints(path)

    # ---------- Laden & Anzeigen ----------

    def _load_publish_and_follow(self, yaml_path: str):
        if not os.path.exists(yaml_path):
            self.get_logger().error(f'YAML not found: {yaml_path}')
            self._last_path, self._last_marker = Path(), Marker()
            return

        with open(yaml_path, 'r') as f:
            data = yaml.safe_load(f) or {}

        frame = data.get('frame_id', self.frame_id)
        path = Path(); path.header = Header(frame_id=frame)

        for p in data.get('poses', []):
            x = float(p.get('x', 0.0)); y = float(p.get('y', 0.0))
            yaw = float(p.get('yaw', 0.0)) if 'yaw' in p else 0.0
            ps = PoseStamped()
            ps.header = Header(frame_id=frame)
            ps.pose.position.x = x; ps.pose.position.y = y
            ps.pose.orientation = yaw_to_quat(yaw)
            path.poses.append(ps)

        m = Marker()
        m.header.frame_id = frame; m.ns='swaths'; m.id=1; m.type = Marker.LINE_LIST; m.scale.x = 0.02
        m.color.r = 1.0; m.color.g = 1.0; m.color.b = 1.0; m.color.a = 1.0
        for s in data.get('swaths', []):
            sxy = s.get('start', {}); exy = s.get('end', {})
            p1, p2 = Point(), Point()
            p1.x = float(sxy.get('x', 0.0)); p1.y = float(sxy.get('y', 0.0))
            p2.x = float(exy.get('x', 0.0)); p2.y = float(exy.get('y', 0.0))
            m.points += [p1, p2]

        self.path_pub.publish(path)
        self.swath_pub.publish(m)
        self._last_path, self._last_marker = path, m
        self.get_logger().info(f'Loaded {len(path.poses)} poses from {yaml_path}')

        if self.auto_follow and len(path.poses) > 0:
            self._start_follow_waypoints(path)

    # ---------- Waypoint Follower ----------

    def _start_follow_waypoints(self, path: Path):
        self.get_logger().info('Waiting for /follow_waypoints...')
        if not self.wp_client.wait_for_server(timeout_sec=10.0):
            self.get_logger().error('Waypoint follower not available.')
            return
        goal = FollowWaypoints.Goal()
        goal.poses = path.poses
        self.get_logger().info(f'Sending {len(goal.poses)} poses to /follow_waypoints')
        self.wp_client.send_goal_async(goal).add_done_callback(self._on_wp_send)

    def _on_wp_send(self, fut):
        handle = fut.result()
        if not handle.accepted:
            self.get_logger().error('FollowWaypoints goal rejected.')
            return
        self.get_logger().info('FollowWaypoints goal accepted.')
        handle.get_result_async().add_done_callback(self._on_wp_result)

    def _on_wp_result(self, fut):
        res = fut.result().result
        self.get_logger().info(f'FollowWaypoints finished with code={res.result}')

    # ---------- Republish ----------

    def _republish(self):
        if self._last_path:
            self.path_pub.publish(self._last_path)
        if self._last_marker:
            self.swath_pub.publish(self._last_marker)

def main():
    rclpy.init()
    node = WowbaoCoverageNode()
    rclpy.spin(node)

if __name__ == '__main__':
    main()
