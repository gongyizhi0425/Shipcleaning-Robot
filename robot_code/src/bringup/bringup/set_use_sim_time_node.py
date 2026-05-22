import os
import rclpy
from rclpy.node import Node

class SimModeChecker(Node):
    def __init__(self):
        super().__init__('sim_mode_checker')
        self.check_and_set_sim_mode()
        self.timer = self.create_timer(5.0, self.check_and_set_sim_mode)
        
    def check_and_set_sim_mode(self):
        try:
            topic_info = self.get_topic_names_and_types()
            sim_topics = [name for name, types in topic_info if 'cmd_vel_sim' in name]
            use_sim = len(sim_topics) > 0
            
            # Environment Variable setzen
            os.environ['USE_SIM'] = str(use_sim).lower()
            
        except Exception as e:
            os.environ['USE_SIM'] = 'false'

def main():
    rclpy.init()
    node = SimModeChecker()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()