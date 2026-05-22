#!/usr/bin/env python3
import argparse
import math
import numpy as np

import rclpy
from rclpy.node import Node
from builtin_interfaces.msg import Duration

from nav_msgs.msg import Odometry
from visualization_msgs.msg import Marker, MarkerArray
from geometry_msgs.msg import Point, Quaternion
from std_msgs.msg import ColorRGBA
import yaml
import os


def yaw_to_quat(yaw):
    """Convert yaw angle to quaternion"""
    q = Quaternion()
    q.w = math.cos(yaw / 2.0)
    q.x = 0.0
    q.y = 0.0  
    q.z = math.sin(yaw / 2.0)
    return q


class CovarianceVisualizer(Node):
    def __init__(self, odom_topic, confidence_sigma, config_file, max_ellipses=1000):
        super().__init__("covariance_visualizer")
        
        # Frequency aus YAML laden
        frequency = self.load_frequency_from_yaml(config_file)
        if frequency is None:
            frequency = 30.0

        self.confidence_sigma = confidence_sigma
        self.max_ellipses = max_ellipses
        
        # Discretetime sampling time with EKF filter frequency
        self.ts = 1.0 / frequency  
        
        # Liste zur Speicherung aller Ellipsen
        self.ellipse_history = []
        self.ellipse_counter = 0
        
        # Discretetime state variables
        self.last_time = None
        self.time_accumulator = 0.0

        # JEDE Odometry-Nachricht sofort verarbeiten (kein Timer!)
        self.sub = self.create_subscription(
            Odometry, 
            odom_topic, 
            self.on_odom,
            100
        )
        self.pub = self.create_publisher(MarkerArray, "/odom_covariance_marker", 10)

    def load_frequency_from_yaml(self, config_file):
        """Lade Frequency aus YAML Config File"""
        if not config_file or not os.path.exists(config_file):
            return None
            
        try:
            with open(config_file, 'r') as file:
                config = yaml.safe_load(file)
            
            if config is None:
                return None
            
            # Möglichkeit 1: Direkt unter root
            if 'frequency' in config:
                return config['frequency']
            
            # Möglichkeit 2: In ekf_filter_node -> ros__parameters
            elif ('ekf_filter_node' in config and 
                  'ros__parameters' in config['ekf_filter_node'] and
                  'frequency' in config['ekf_filter_node']['ros__parameters']):
                return config['ekf_filter_node']['ros__parameters']['frequency']
            
            return None
                
        except Exception:
            return None

    def discretetime_update(self, current_time):
        """Discretetime update mit der geladenen Frequency"""
        if self.last_time is None:
            self.last_time = current_time
            return True
            
        dt = current_time - self.last_time
        self.last_time = current_time
        
        self.time_accumulator += dt
        
        if self.time_accumulator >= self.ts:
            self.time_accumulator = 0.0
            return True
        
        return False

    def create_ellipse_markers(self, msg, cov_xy, marker_id_offset):
        """Erstellt eine Ellipse für die aktuelle Position und gibt die Marker zurück"""
        try:
            vals, vecs = np.linalg.eigh(cov_xy)
            vals = np.maximum(vals, 1e-9)
            
            order = vals.argsort()[::-1]
            vals = vals[order]
            vecs = vecs[:, order]

            scaling_factor = self.confidence_sigma 
            
            sx = scaling_factor * math.sqrt(vals[0])
            sy = scaling_factor * math.sqrt(vals[1])

            yaw = math.atan2(vecs[1, 0], vecs[0, 0])

            markers = []

            m_filled = Marker()
            m_filled.header = msg.header
            m_filled.ns = "odom_covariance"
            m_filled.id = marker_id_offset
            m_filled.type = Marker.CYLINDER
            m_filled.action = Marker.ADD
            m_filled.lifetime = Duration(sec=0, nanosec=0)

            m_filled.pose.position = msg.pose.pose.position
            m_filled.pose.orientation = yaw_to_quat(yaw)

            m_filled.scale.x = max(2.0 * sx, 0.01)
            m_filled.scale.y = max(2.0 * sy, 0.01)
            m_filled.scale.z = 0.02

            m_filled.pose.position.z += 0.01

            age_factor = len(self.ellipse_history) / self.max_ellipses if self.ellipse_history else 0
            alpha = max(0.1, 0.3 * (1.0 - age_factor * 0.5))  
            
            gray_value = 0.7  
            m_filled.color.r = gray_value
            m_filled.color.g = gray_value
            m_filled.color.b = gray_value
            m_filled.color.a = alpha

            markers.append(m_filled)

            return markers

        except Exception:
            return []

    def on_odom(self, msg: Odometry):
        """Wird bei JEDER Odometry-Nachricht aufgerufen"""
        try:
            current_time = self.get_clock().now().nanoseconds / 1e9
            
            if not self.discretetime_update(current_time):
                return

            cov = np.array(msg.pose.covariance).reshape(6, 6)
            cov_xy = cov[:2, :2]

            if np.any(np.isnan(cov_xy)) or np.any(np.isinf(cov_xy)):
                return

            new_markers = self.create_ellipse_markers(msg, cov_xy, self.ellipse_counter)
            
            if new_markers:
                self.ellipse_history.extend(new_markers)
                self.ellipse_counter += 1

                if len(self.ellipse_history) > self.max_ellipses:
                    self.ellipse_history = self.ellipse_history[1:]

            marker_array = MarkerArray()
            marker_array.markers = self.ellipse_history.copy()
            self.pub.publish(marker_array)

        except Exception:
            pass


def main():
    parser = argparse.ArgumentParser(description='Visualize odometry covariance as persistent ellipses along the path')
    parser.add_argument("--odom_topic", default="/odometry/filtered", help="Odometry topic to subscribe to")
    parser.add_argument("--confidence", type=float, default=2.0, help="Confidence level in sigma (1=68%, 2=95%, 3=99%)")
    parser.add_argument("--max_ellipses", type=int, default=1000, help="Maximum number of ellipses to keep in history")
    parser.add_argument('--ekf_config', type=str, required=True, help='Path to EKF config YAML file')
    
    args = parser.parse_args()

    rclpy.init()
    node = CovarianceVisualizer(
        args.odom_topic, 
        args.confidence, 
        args.ekf_config,
        args.max_ellipses
    )
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()