#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from visualization_msgs.msg import Marker, MarkerArray
from nav_msgs.msg import Path
import cv2
import numpy as np
from datetime import datetime
import os
from threading import Lock

class MapVisualizer(Node):
    def __init__(self):
        super().__init__('map_visualizer')
        
        # Pfade
        self.map_path = '/root/ros2_ws/src/maps/map.png'
        self.output_dir = '/root/ros2_ws/src/covariance/'
        
        os.makedirs(self.output_dir, exist_ok=True)
        
        self.original_map = cv2.imread(self.map_path)
        if self.original_map is None:
            self.get_logger().error(f"Konnte Map nicht laden von: {self.map_path}")
            return
        
        self.get_logger().info(f"Map geladen: {self.original_map.shape}")
        
        self.map_height, self.map_width = self.original_map.shape[:2]
        self.pixels_per_meter = 100
        self.offset_x = 1.0
        self.offset_y = 1.0
        
        self.uwb_pose_path_points = []
        self.odom_path_points = []
        self.covariance_markers = []
        
        self.lock = Lock()
        self.data_received = False
        self.visualization_created = False
        
        self.uwb_pose_path_sub = self.create_subscription(
            Path,
            'uwb_pose_path',
            self.uwb_pose_path_callback,
            10)
        
        self.odom_path_sub = self.create_subscription(
            Path,
            'odom_path', 
            self.odom_path_callback,
            10)
        
        self.covariance_sub = self.create_subscription(
            MarkerArray,
            '/odom_covariance_marker',
            self.covariance_callback,
            10)
        
        # Timer zum Überprüfen, ob Daten empfangen wurden
        self.timer = self.create_timer(2.0, self.check_and_save)

    def world_to_pixel(self, x, y):
        pixel_x = int(self.map_width / 2 + x * self.pixels_per_meter)
        pixel_y = int(self.map_height / 2 - y * self.pixels_per_meter)
        return pixel_x, pixel_y

    def uwb_pose_path_callback(self, msg):
        with self.lock:
            self.data_received = True
            for pose in msg.poses:
                x = pose.pose.position.x  
                y = pose.pose.position.y 
                self.uwb_pose_path_points.append((x, y))

    def odom_path_callback(self, msg):
        with self.lock:
            self.data_received = True
            for pose in msg.poses:
                x = pose.pose.position.x  
                y = pose.pose.position.y 
                self.odom_path_points.append((x, y))

    def covariance_callback(self, msg):
        with self.lock:
            self.data_received = True
            for marker in msg.markers:
                if marker.ns == "odom_covariance":
                    # MARKER KOPIEREN bevor Änderungen!
                    marker_copy = Marker()
                    marker_copy.header = marker.header
                    marker_copy.ns = marker.ns
                    marker_copy.id = marker.id
                    marker_copy.type = marker.type
                    marker_copy.action = marker.action
                    marker_copy.pose = marker.pose  # Wird kopiert
                    marker_copy.scale = marker.scale
                    marker_copy.color = marker.color
                    marker_copy.lifetime = marker.lifetime
                    self.covariance_markers.append(marker_copy)

    def add_grid(self, image):
        height, width = image.shape[:2]
        center_x, center_y = width // 2, height // 2
        
        grid_color = (200, 200, 200)
        grid_alpha = 0.3
        
        overlay = image.copy()
        grid_spacing_m = 1.0
        grid_spacing_px = int(grid_spacing_m * self.pixels_per_meter)
        
        x = center_x
        while x < width:
            cv2.line(overlay, (x, 0), (x, height), grid_color, 1)
            x += grid_spacing_px
        
        x = center_x - grid_spacing_px
        while x >= 0:
            cv2.line(overlay, (x, 0), (x, height), grid_color, 1)
            x -= grid_spacing_px
        
        y = center_y
        while y < height:
            cv2.line(overlay, (0, y), (width, y), grid_color, 1)
            y += grid_spacing_px
        
        y = center_y - grid_spacing_px
        while y >= 0:
            cv2.line(overlay, (0, y), (width, y), grid_color, 1)
            y -= grid_spacing_px
        
        cv2.addWeighted(overlay, grid_alpha, image, 1 - grid_alpha, 0, image)

    def add_scale(self, image):
        height, width = image.shape[:2]
        center_x, center_y = width // 2, height // 2
        
        cv2.drawMarker(image, (center_x, center_y), (255, 0, 0), 
                      markerType=cv2.MARKER_CROSS, markerSize=20, thickness=2)
        cv2.putText(image, "(0,0)", (center_x + 10, center_y - 10), 
                   cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 0, 0), 1)
        
        cv2.line(image, (50, height-50), (width-50, height-50), (0, 0, 0), 2)
        
        max_x_meters = int((width // 2 - 50) / self.pixels_per_meter)
        for meter in range(-max_x_meters, max_x_meters + 1):
            if meter == 0:
                continue
            x_pixel = center_x + meter * self.pixels_per_meter
            if 50 <= x_pixel <= width - 50:
                cv2.line(image, (x_pixel, height-50), (x_pixel, height-40), (0, 0, 0), 2)
                cv2.putText(image, f"{meter}m", (x_pixel-10, height-25), 
                           cv2.FONT_HERSHEY_SIMPLEX, 0.4, (0, 0, 0), 1)
        
        cv2.line(image, (50, 50), (50, height-50), (0, 0, 0), 2)
        
        max_y_meters = int((height // 2 - 50) / self.pixels_per_meter)
        for meter in range(-max_y_meters, max_y_meters + 1):
            if meter == 0:
                continue
            y_pixel = center_y - meter * self.pixels_per_meter
            if 50 <= y_pixel <= height - 50:
                cv2.line(image, (50, y_pixel), (60, y_pixel), (0, 0, 0), 2)
                cv2.putText(image, f"{meter}m", (10, y_pixel+5), 
                           cv2.FONT_HERSHEY_SIMPLEX, 0.4, (0, 0, 0), 1)

    def draw_path(self, image, points, color, thickness=1):
        if len(points) < 2:
            return
            
        pixel_points = []
        for x, y in points:
            px, py = self.world_to_pixel(x, y)
            if 0 <= px < image.shape[1] and 0 <= py < image.shape[0]:
                pixel_points.append((px, py))
        
        for i in range(len(pixel_points) - 1):
            cv2.line(image, pixel_points[i], pixel_points[i+1], color, thickness)

    def draw_covariance(self, image, marker):
        x = marker.pose.position.x
        y = marker.pose.position.y
        
        px, py = self.world_to_pixel(x, y)
        
        if not (0 <= px < image.shape[1] and 0 <= py < image.shape[0]):
            return
        
        radius_x = max(2, int(marker.scale.x * self.pixels_per_meter / 2))
        radius_y = max(2, int(marker.scale.y * self.pixels_per_meter / 2))
        
        overlay = image.copy()
        cv2.ellipse(overlay, (px, py), (radius_x, radius_y), 
                0, 0, 360, (128, 128, 128), -1)
        
        alpha = 0.05
        cv2.addWeighted(overlay, alpha, image, 1 - alpha, 0, image)

    def create_visualization(self):
        with self.lock:
            if self.visualization_created:
                return
                
            try:
                visualization = self.original_map.copy()
                
                self.add_grid(visualization)
                self.add_scale(visualization)
                
                for marker in self.covariance_markers:
                    self.draw_covariance(visualization, marker)
                
                self.draw_path(visualization, self.uwb_pose_path_points, (0, 255, 0), 1)
                self.draw_path(visualization, self.odom_path_points, (0, 0, 255), 1)
                
                timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
                output_path = os.path.join(self.output_dir, f"map_visualization_{timestamp}.png")
                
                cv2.imwrite(output_path, visualization, [cv2.IMWRITE_PNG_COMPRESSION, 0])
                self.get_logger().info(f"Visualisierung gespeichert: {output_path}")
                
                self.visualization_created = True
                return True
                
            except Exception as e:
                self.get_logger().error(f"Fehler beim Speichern: {str(e)}")
                return False

    def check_and_save(self):
        # Warte auf Daten, bevor das Bild erstellt wird
        if self.data_received and not self.visualization_created:
            self.get_logger().info("Daten empfangen, erstelle Visualisierung...")
            if self.create_visualization():
                self.get_logger().info("Visualisierung erfolgreich erstellt. Beende Knoten.")
                # Timer zerstören und Knoten beenden
                self.timer.destroy()
                rclpy.shutdown()

def main(args=None):
    rclpy.init(args=args)
    node = MapVisualizer()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        # Falls noch nicht gespeichert, versuche es jetzt
        if not node.visualization_created:
            node.create_visualization()
        node.destroy_node()

if __name__ == '__main__':
    main()