#!/usr/bin/env python3
# this action client computes a coverage path using the opennav_coverage_path package
# and republishes the resulting waypoints as MarkerArray for the Nav Through Pose package
import os, math, yaml, rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSDurabilityPolicy, QoSHistoryPolicy
from rclpy.action import ActionClient
from visualization_msgs.msg import Marker, MarkerArray
from geometry_msgs.msg import Point, PoseStamped, Quaternion
from std_msgs.msg import Header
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
        self.repub_hz     = float(os.environ.get('REPUBLISH_HZ', '2.0'))
        self.yaml_in      = os.environ.get('FCPP_INPUT',  '/root/ros2_ws/src/maps/fcpp.yaml')
        self.yaml_out     = os.environ.get('FCPP_OUTPUT', '/root/ros2_ws/src/maps/fcpp.yaml')
        self.frame_id     = os.environ.get('FRAME_ID',    'map')
        self.swath_angle  = float(os.environ.get('SWATH_ANGLE', '0.0'))
        self.headland_en  = get_env_bool('HEADLAND', False)
        self.headland_w   = float(os.environ.get('HEADLAND_WIDTH', '0.25'))

        # Polygon-Rechteck: "xmin,ymin,xmax,ymax"
        rect_str = os.environ.get('POLY_RECT', '0.25,0.25,2.75,2.75')
        xmin,ymin,xmax,ymax = [float(s) for s in rect_str.split(',')]
        self.polygon = [(xmin,ymin),(xmax,ymin),(xmax,ymax),(xmin,ymax),(xmin,ymin)]  # geschlossen, CCW

        # QoS: Transient Local -> RViz sieht immer den letzten Stand
        qos = QoSProfile(depth=1)
        qos.reliability = QoSReliabilityPolicy.RELIABLE
        qos.durability  = QoSDurabilityPolicy.TRANSIENT_LOCAL
        qos.history     = QoSHistoryPolicy.KEEP_LAST

        # Topic auf 'waypoints' geändert für waypoint_follower
        self.waypoints_pub = self.create_publisher(MarkerArray, '/waypoints', qos)
        self.swath_pub = self.create_publisher(Marker,'/coverage_swaths', qos)

        # Action Clients
        self.cc_client  = ActionClient(self, ComputeCoveragePath, '/compute_coverage_path')

        # Ablauf
        if self.compute:
            self._compute_then_publish()
        else:
            self._load_and_publish(self.yaml_in)

        # regelmäßiges Republishing für RViz
        period = 1.0/max(self.repub_hz, 0.1)
        self.timer = self.create_timer(period, self._republish)

        self._last_waypoints = None
        self._last_marker = None

    # ---------- Compute-Coverage ----------

    def _compute_then_publish(self):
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

        self.cc_client.send_goal_async(goal).add_done_callback(self._on_cc_send)

    def _on_cc_send(self, fut):
        handle = fut.result()
        if not handle.accepted:
            return
        handle.get_result_async().add_done_callback(self._on_cc_result)

    def _on_cc_result(self, fut):
        res = fut.result().result

        # Waypoints als MarkerArray für waypoint_follower erstellen
        waypoints = MarkerArray()
        now = self.get_clock().now()
        
        for i, ps in enumerate(res.nav_path.poses):
            marker = Marker()
            marker.header.frame_id = ps.header.frame_id or self.frame_id
            marker.header.stamp = now.to_msg()
            marker.ns = "waypoints"
            marker.id = i
            marker.type = Marker.ARROW
            marker.action = Marker.ADD
            
            # Position und Orientation
            marker.pose = ps.pose
            
            # Größe des Pfeils
            marker.scale.x = 0.1  # Länge
            marker.scale.y = 0.01  # Breite
            marker.scale.z = 0.001  # Höhe
            
            # Farbe (Grün)
            marker.color.r = 0.0
            marker.color.g = 1.0
            marker.color.b = 0.0
            marker.color.a = 1.0
            
            waypoints.markers.append(marker)

        # Marker aus Swaths mit korrektem Zeitstempel
        m = Marker()
        m.header.frame_id = res.coverage_path.header.frame_id or self.frame_id
        m.header.stamp = now.to_msg()
        m.ns = 'swaths'; m.id = 1; m.type = Marker.LINE_LIST; m.scale.x = 0.02
        m.color.r = 1.0; m.color.g = 1.0; m.color.b = 1.0; m.color.a = 1.0
        for s in res.coverage_path.swaths:
            p1, p2 = Point(), Point()
            p1.x, p1.y = float(s.start.x), float(s.start.y)
            p2.x, p2.y = float(s.end.x),   float(s.end.y)
            m.points += [p1, p2]

        # Publish & merken
        self.waypoints_pub.publish(waypoints)
        self.swath_pub.publish(m)
        self._last_waypoints, self._last_marker = waypoints, m

        # YAML schreiben - KORRIGIERTES FORMAT für NavigateThroughPoses
        os.makedirs(os.path.dirname(self.yaml_out), exist_ok=True)
        
        # Format 1: Kompatibles Format für NavigateThroughPoses Action
        nav2_format = {
            'poses': [
                {
                    'header': {
                        'frame_id': self.frame_id,
                        'stamp': {'sec': 0, 'nanosec': 0}
                    },
                    'pose': {
                        'position': {
                            'x': float(ps.pose.position.x),
                            'y': float(ps.pose.position.y),
                            'z': float(ps.pose.position.z)
                        },
                        'orientation': {
                            'x': float(ps.pose.orientation.x),
                            'y': float(ps.pose.orientation.y),
                            'z': float(ps.pose.orientation.z),
                            'w': float(ps.pose.orientation.w)
                        }
                    }
                } for ps in res.nav_path.poses
            ]
        }
        
        # Format 2: Ursprüngliches Format (für Kompatibilität)
        original_format = {
            'frame_id': self.frame_id,
            'poses': [
                {
                    'pose': {
                        'position': {
                            'x': float(ps.pose.position.x),
                            'y': float(ps.pose.position.y),
                            'z': float(ps.pose.position.z)
                        },
                        'orientation': {
                            'x': float(ps.pose.orientation.x),
                            'y': float(ps.pose.orientation.y),
                            'z': float(ps.pose.orientation.z),
                            'w': float(ps.pose.orientation.w)
                        }
                    }
                } for ps in res.nav_path.poses
            ],
            'swaths': [
                {
                    'start': {'x': float(s.start.x), 'y': float(s.start.y)},
                    'end':   {'x': float(s.end.x),   'y': float(s.end.y)}
                } for s in res.coverage_path.swaths
            ]
        }

        # Beide Formate speichern
        nav2_yaml_path = self.yaml_out.replace('.yaml', '_nav2.yaml')
        with open(nav2_yaml_path, 'w') as f:
            yaml.safe_dump(nav2_format, f, default_flow_style=False)
        
        with open(self.yaml_out, 'w') as f:
            yaml.safe_dump(original_format, f, default_flow_style=False)
        
        self.get_logger().info(f'Generated {len(res.nav_path.poses)} waypoints')
        self.get_logger().info(f'Nav2-compatible YAML saved to: {nav2_yaml_path}')
        self.get_logger().info(f'Original YAML saved to: {self.yaml_out}')
        
        # Automatisch die Nav2-Action ausführen (optional)
        self._execute_nav2_action(nav2_yaml_path)

    def _execute_nav2_action(self, yaml_path: str):
        """Führt automatisch die NavigateThroughPoses Action aus"""
        try:
            import subprocess
            cmd = [
                'ros2', 'action', 'send_goal', 
                '/navigate_through_poses', 
                'nav2_msgs/action/NavigateThroughPoses',
                f"$(cat {yaml_path})"
            ]
            self.get_logger().info('Executing Nav2 action...')
            # Hier könnte man subprocess verwenden, aber wegen Shell-Expansion ist es komplex
            # Stattdessen zeigen wir den Befehl an
            self.get_logger().info(f'Run manually: ros2 action send_goal /navigate_through_poses nav2_msgs/action/NavigateThroughPoses "$(cat {yaml_path})"')
            
        except Exception as e:
            self.get_logger().warn(f'Could not auto-execute Nav2 action: {e}')

    # ---------- Laden & Anzeigen ----------

    def _load_and_publish(self, yaml_path: str):
        if not os.path.exists(yaml_path):
            self._last_waypoints, self._last_marker = MarkerArray(), Marker()
            return

        with open(yaml_path, 'r') as f:
            data = yaml.safe_load(f) or {}

        frame = data.get('frame_id', self.frame_id)
        waypoints = MarkerArray()
        now = self.get_clock().now()

        # Waypoints aus YAML laden und als MarkerArray erstellen
        poses_data = data.get('poses', [])
        for i, p in enumerate(poses_data):
            # Prüfe ob altes Format (direkt x,y) oder neues Format (pose-Struktur)
            if 'pose' in p:
                # Neues Format
                pos = p['pose']['position']
                orient = p['pose']['orientation']
                x = float(pos.get('x', 0.0))
                y = float(pos.get('y', 0.0))
                z = float(pos.get('z', 0.0))
                qx = float(orient.get('x', 0.0))
                qy = float(orient.get('y', 0.0))
                qz = float(orient.get('z', 0.0))
                qw = float(orient.get('w', 1.0))
            else:
                # Altes Format (Kompatibilität)
                x = float(p.get('x', 0.0))
                y = float(p.get('y', 0.0))
                z = 0.0
                yaw = float(p.get('yaw', 0.0)) if 'yaw' in p else 0.0
                qx, qy, qz, qw = 0.0, 0.0, math.sin(yaw*0.5), math.cos(yaw*0.5)
            
            marker = Marker()
            marker.header.frame_id = frame
            marker.header.stamp = now.to_msg()
            marker.ns = "waypoints"
            marker.id = i
            marker.type = Marker.ARROW
            marker.action = Marker.ADD
            
            marker.pose.position.x = x
            marker.pose.position.y = y
            marker.pose.position.z = z
            marker.pose.orientation.x = qx
            marker.pose.orientation.y = qy
            marker.pose.orientation.z = qz
            marker.pose.orientation.w = qw
            
            marker.scale.x = 0.3
            marker.scale.y = 0.05
            marker.scale.z = 0.02
            
            marker.color.r = 0.0
            marker.color.g = 1.0
            marker.color.b = 0.0
            marker.color.a = 1.0
            
            waypoints.markers.append(marker)

        # Marker mit korrektem Zeitstempel
        m = Marker()
        m.header.frame_id = frame
        m.header.stamp = now.to_msg()
        m.ns='swaths'; m.id=1; m.type = Marker.LINE_LIST; m.scale.x = 0.02
        m.color.r = 1.0; m.color.g = 1.0; m.color.b = 1.0; m.color.a = 1.0
        for s in data.get('swaths', []):
            sxy = s.get('start', {}); exy = s.get('end', {})
            p1, p2 = Point(), Point()
            p1.x = float(sxy.get('x', 0.0)); p1.y = float(sxy.get('y', 0.0))
            p2.x = float(exy.get('x', 0.0)); p2.y = float(exy.get('y', 0.0))
            m.points += [p1, p2]

        self.waypoints_pub.publish(waypoints)
        self.swath_pub.publish(m)
        self._last_waypoints, self._last_marker = waypoints, m

    # ---------- Republish ----------

    def _republish(self):
        if self._last_waypoints:
            # Zeitstempel beim Republishing aktualisieren
            now = self.get_clock().now()
            for marker in self._last_waypoints.markers:
                marker.header.stamp = now.to_msg()
            self.waypoints_pub.publish(self._last_waypoints)
        
        if self._last_marker:
            self._last_marker.header.stamp = self.get_clock().now().to_msg()
            self.swath_pub.publish(self._last_marker)

def main():
    rclpy.init()
    node = WowbaoCoverageNode()
    rclpy.spin(node)

if __name__ == '__main__':
    main()