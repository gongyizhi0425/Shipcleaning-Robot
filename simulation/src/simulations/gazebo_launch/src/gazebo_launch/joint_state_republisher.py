#!/usr/bin/env python3
"""
Joint State Republisher - this node changes the timestamps of joint state messages and inverts the
direction of the left wheel to match the encoder values of the real robot.
Adds Gaussian noise to position and velocity.

python3 src/analyze_joint_noise.py rosbags/rosbag_square

"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from rclpy.time import Time
import numpy as np


class JointStateRepublisher(Node):
    def __init__(self):
        super().__init__('joint_state_republisher')
        
        # Parameters
        self.declare_parameter('input_topic', '/joint_states_sim')
        self.declare_parameter('output_topic', '/joint_states')
        self.declare_parameter('position_noise_std', 0.0)  # rad - Encoder noise 0.008030
        self.declare_parameter('velocity_noise_std', 0.0)   # rad/s - Velocity measurement noise 0.220603
        
        input_topic = self.get_parameter('input_topic').value
        output_topic = self.get_parameter('output_topic').value
        self.position_noise_std = self.get_parameter('position_noise_std').value
        self.velocity_noise_std = self.get_parameter('velocity_noise_std').value
        
        # Subscriber and Publisher
        self.subscription = self.create_subscription(
            JointState,
            input_topic,
            self.joint_state_callback,
            10
        )
        
        self.publisher = self.create_publisher(
            JointState,
            output_topic,
            10
        )
        
        self.get_logger().info(f'Joint State Republisher started: {input_topic} -> {output_topic}')
        self.get_logger().info('Using system time for header stamps')
        self.get_logger().info(f'Position noise std: {self.position_noise_std} rad')
        self.get_logger().info(f'Velocity noise std: {self.velocity_noise_std} rad/s')
        
    def joint_state_callback(self, msg):
        """Callback to republish joint states with current system time and added noise"""
        # Create new message with updated timestamp
        new_msg = JointState()
        new_msg.header.stamp = self.get_clock().now().to_msg()
        new_msg.header.frame_id = msg.header.frame_id
        new_msg.name = msg.name
        
        # Invert direction for left wheel (wheel1_joint) and add noise
        new_msg.position = list(msg.position)
        new_msg.velocity = list(msg.velocity)
        new_msg.effort = list(msg.effort)
        
        for i, name in enumerate(msg.name):
            # Add Gaussian noise to position and velocity
            position_noise = np.random.normal(0, self.position_noise_std)
            velocity_noise = np.random.normal(0, self.velocity_noise_std)
            
            if name == 'wheel1_joint':
                new_msg.position[i] = -msg.position[i] + position_noise
                new_msg.velocity[i] = -msg.velocity[i] + velocity_noise
            else:
                new_msg.position[i] = msg.position[i] + position_noise
                new_msg.velocity[i] = msg.velocity[i] + velocity_noise
        
        self.publisher.publish(new_msg)


def main(args=None):
    rclpy.init(args=args)
    node = JointStateRepublisher()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
