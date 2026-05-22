# IMU msgs in Simulation

## Overview
This document explains how to integrate IMU messages from a simulation into the `ros_robot_controller_node.py` edge node. The IMU data from the simulation must match the expected format used by the node to ensure seamless operation.

## Expected IMU Message Format
The `ros_robot_controller_node.py` expects IMU messages to follow the `sensor_msgs/Imu` message type. Below is the structure and required fields:

### Message Fields
- **Header**
  - `frame_id`: The frame in which the IMU data is measured (e.g., `imu_link`).
  - `stamp`: The timestamp of the measurement.
- **Orientation**
  - `w, x, y, z`: Quaternion values for orientation (can be set to `0.0` if unused).
- **Linear Acceleration**
  - `x, y, z`: Linear acceleration in $m/s^2$.
- **Angular Velocity**
  - `x, y, z`: Angular velocity in $rad/s$.
- **Covariance Matrices**
  - `orientation_covariance`: Covariance for orientation.
  - `angular_velocity_covariance`: Covariance for angular velocity.
  - `linear_acceleration_covariance`: Covariance for linear acceleration.

### Example Message
Below is an example of an IMU message that the simulation should publish:

```python
msg = Imu()
msg.header.frame_id = 'imu_link'  # Frame of the IMU
msg.header.stamp = node.get_clock().now().to_msg()  # Timestamp

msg.orientation.w = 0.0
msg.orientation.x = 0.0
msg.orientation.y = 0.0
msg.orientation.z = 0.0

msg.linear_acceleration.x = 0.0  # Example values
msg.linear_acceleration.y = 0.0
msg.linear_acceleration.z = -9.81

msg.angular_velocity.x = 0.0
msg.angular_velocity.y = 0.0
msg.angular_velocity.z = 0.0

msg.orientation_covariance = [0.01, 0.0, 0.0,
                              0.0, 0.01, 0.0,
                              0.0, 0.0, 0.01]
msg.angular_velocity_covariance = [0.01, 0.0, 0.0,
                                    0.0, 0.01, 0.0,
                                    0.0, 0.0, 0.01]
msg.linear_acceleration_covariance = [0.0004, 0.0, 0.0,
                                       0.0, 0.0004, 0.0,
                                       0.0, 0.0, 0.004]
```

## Integration Steps
1. **Subscribe to the Simulation Topic**
   - The simulation should publish IMU data on a specific topic (e.g., `/simulation/imu`).
   - Update the `ros_robot_controller_node.py` to subscribe to this topic:

   ```python
   self.create_subscription(Imu, '/simulation/imu', self.simulation_imu_callback, 10)
   
   def simulation_imu_callback(self, msg):
       self.imu_pub.publish(msg)
   ```

2. **Ensure Data Consistency**
   - Verify that the simulation publishes data in the expected format.
   - Test the integration to ensure the node processes the data correctly.

## Summary
By ensuring the simulation publishes IMU messages in the correct format, the `ros_robot_controller_node.py` can seamlessly process and utilize the data. This allows the node to function as intended, even without hardware.
