# How to use:
# Adjust name of input and output rosbag files in the main function below.

# python3 src/scripts/rosbag_smoother.py

# This script reads a ROS2 bag file, smooths the /uwb_pose and /joint_states topics using a moving average

import rosbag2_py
from rclpy.serialization import deserialize_message, serialize_message
from geometry_msgs.msg import PoseWithCovarianceStamped
from sensor_msgs.msg import JointState
import numpy as np
from collections import deque

def smooth_uwb_pose(input_path, output_path):
    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(uri=input_path, storage_id='sqlite3'),
        rosbag2_py.ConverterOptions('', '')
    )
    
    writer = rosbag2_py.SequentialWriter()
    writer.open(
        rosbag2_py.StorageOptions(uri=output_path, storage_id='sqlite3'),
        rosbag2_py.ConverterOptions('', '')
    )
    
    for topic_meta in reader.get_all_topics_and_types():
        writer.create_topic(topic_meta)
    
    smoothed_uwb_topic = rosbag2_py.TopicMetadata(
        name='/uwb_pose_smoothed',
        type='geometry_msgs/msg/PoseWithCovarianceStamped',
        serialization_format='cdr'
    )
    writer.create_topic(smoothed_uwb_topic)
    
    smoothed_joint_topic = rosbag2_py.TopicMetadata(
        name='/joint_states_smoothed',
        type='sensor_msgs/msg/JointState',
        serialization_format='cdr'
    )
    writer.create_topic(smoothed_joint_topic)
    
    uwb_buffer = deque(maxlen=10)
    joint_buffer = deque(maxlen=10)
    
    while reader.has_next():
        topic, data, timestamp = reader.read_next()
        writer.write(topic, data, timestamp)
        
        if topic == '/uwb_pose':
            msg = deserialize_message(data, PoseWithCovarianceStamped)
            uwb_buffer.append(msg)
            
            if len(uwb_buffer) == 10:
                # Movinge average
                x_vals = [m.pose.pose.position.x for m in uwb_buffer]
                y_vals = [m.pose.pose.position.y for m in uwb_buffer]
                z_vals = [m.pose.pose.position.z for m in uwb_buffer]
                
                qx_vals = [m.pose.pose.orientation.x for m in uwb_buffer]
                qy_vals = [m.pose.pose.orientation.y for m in uwb_buffer]
                qz_vals = [m.pose.pose.orientation.z for m in uwb_buffer]
                qw_vals = [m.pose.pose.orientation.w for m in uwb_buffer]
                
                smoothed_msg = PoseWithCovarianceStamped()
                smoothed_msg.header = uwb_buffer[-1].header
                
                # Einfacher gleitender Durchschnitt für Position
                smoothed_msg.pose.pose.position.x = float(np.mean(x_vals))
                smoothed_msg.pose.pose.position.y = float(np.mean(y_vals))
                smoothed_msg.pose.pose.position.z = float(np.mean(z_vals))
                
                # Durchschnittliche Quaternion und Normalisierung
                q_avg = np.array([
                    np.mean(qx_vals),
                    np.mean(qy_vals),
                    np.mean(qz_vals),
                    np.mean(qw_vals)
                ])
                q_avg = q_avg / np.linalg.norm(q_avg)
                
                smoothed_msg.pose.pose.orientation.x = float(q_avg[0])
                smoothed_msg.pose.pose.orientation.y = float(q_avg[1])
                smoothed_msg.pose.pose.orientation.z = float(q_avg[2])
                smoothed_msg.pose.pose.orientation.w = float(q_avg[3])
                
                # Kovarianz beibehalten
                smoothed_msg.pose.covariance = list(uwb_buffer[-1].pose.covariance)
                
                smoothed_data = serialize_message(smoothed_msg)
                writer.write('/uwb_pose_smoothed', smoothed_data, timestamp)
        
        elif topic == '/joint_states':
            msg = deserialize_message(data, JointState)
            joint_buffer.append(msg)
            
            if len(joint_buffer) == 10:
                smoothed_joint_msg = JointState()
                smoothed_joint_msg.header = joint_buffer[-1].header
                smoothed_joint_msg.name = joint_buffer[-1].name
                
                # Gleitender Durchschnitt für Position, Velocity und Effort
                num_joints = len(joint_buffer[-1].name)
                smoothed_joint_msg.position = []
                smoothed_joint_msg.velocity = []
                smoothed_joint_msg.effort = []
                
                for i in range(num_joints):
                    if joint_buffer[-1].position:
                        pos_vals = [m.position[i] for m in joint_buffer if len(m.position) > i]
                        smoothed_joint_msg.position.append(float(np.mean(pos_vals)))
                    
                    if joint_buffer[-1].velocity:
                        vel_vals = [m.velocity[i] for m in joint_buffer if len(m.velocity) > i]
                        smoothed_joint_msg.velocity.append(float(np.mean(vel_vals)))
                    
                    if joint_buffer[-1].effort:
                        eff_vals = [m.effort[i] for m in joint_buffer if len(m.effort) > i]
                        smoothed_joint_msg.effort.append(float(np.mean(eff_vals)))
                
                smoothed_joint_data = serialize_message(smoothed_joint_msg)
                writer.write('/joint_states_smoothed', smoothed_joint_data, timestamp)

if __name__ == "__main__":
    input_bag = "/root/ros2_ws/rosbags/rosbag_20260120_030746"
    output_bag = "/root/ros2_ws/rosbags/rosbag_20260120_030746_smoothed"
    smooth_uwb_pose(input_bag, output_bag)