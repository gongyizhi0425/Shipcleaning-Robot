# apply_downward_force.py
import rclpy
from rclpy.node import Node
from tf2_ros import Buffer
from tf2_msgs.msg import TFMessage
import numpy as np
from scipy.spatial.transform import Rotation as R
from ros_gz_interfaces.msg import EntityWrench
from ros_gz_interfaces.msg import Entity
from geometry_msgs.msg import Wrench, Vector3
from std_msgs.msg import Header
from tf2_ros import TransformException
from collections import deque


class DownwardForceNode(Node):
    def __init__(self):
        super().__init__('downward_force_node')
        self.timer = self.create_timer(0.01, self.publish_force)
        self.force_magnitude = 150
        self.get_logger().info("Node started - timer created")
        self.first_call = True  # 标记首次调用
        self.tf_buffer = Buffer(cache_time=rclpy.duration.Duration(seconds=10.0))
        self.tf_sub = self.create_subscription(
            TFMessage,
            '/tf_fixed',
            self.tf_callback,
            100
        )

        # Publisher to ROS topic (bridge will forward to Gazebo)
        self.wrench_pub = self.create_publisher(
            EntityWrench,
            '/wrench_persistent',  # 必须与 bridge 配置一致，ros2中的话题名
            10
        )
        self.clear_pub = self.create_publisher(
            Entity,
            '/wrench_clear',  # ROS topic name
            10
        )

        # 力矩 = torque_coeff * force_per_wheel
        self.torque_coeff_x = 0.0  # 对称抵消
        self.torque_coeff_y = +0.11296  # 计算得出: -0.09213 -0.09213 + 0.07130
        self.torque_coeff_z = 0.0

        # === 滑动窗口滤波器 ===
        self.window_size = 10  # 窗口大小（5帧 ≈ 50ms @ 100Hz）
        self.force_buffer = deque(maxlen=self.window_size)

        # 初始化缓冲区
        initial_force = np.array([0.0, 0.0, -self.force_magnitude])
        for _ in range(self.window_size):
            self.force_buffer.append(initial_force.copy())

        self.get_logger().info(f"Downward force node initialized with moving window (size={self.window_size})")

        self.send_count = 0
        self.total_latency = 0.0
        self.get_logger().info("Downward force node initialized")
        self.get_logger().info("Downward force node started with ROS-Gazebo interface")
        self.get_logger().info("Using message: ros_gz_interfaces/msg/EntityWrench")

    def tf_callback(self, msg):
        """将 /tf_fixed 的 transforms 注入 buffer"""
        for transform in msg.transforms:
            if transform.header.stamp.sec == 0 and transform.header.stamp.nanosec == 0:
                transform.header.stamp = self.get_clock().now().to_msg()
            self.tf_buffer.set_transform(transform, "apply_downward_force_node")

    def publish_force(self):
        self.get_logger().info("publish_force() called")
        try:
            # 从 buffer 查找 wowbao/base_link 的变换
            trans = self.tf_buffer.lookup_transform(
                target_frame='world',
                source_frame='wowbao',
                time=rclpy.time.Time(),
                timeout=rclpy.duration.Duration(seconds=0.1)
            )

            # 提取四元数并计算旋转
            q = trans.transform.rotation
            rot = R.from_quat([q.x, q.y, q.z, q.w])
            rotation_matrix = rot.as_matrix()

            # 计算总力（垂直向下）
            total_force_magnitude = self.force_magnitude  # 确保使用类属性
            force_per_wheel = total_force_magnitude / 3.0

            local_force = np.array([0.0, 0.0, -self.force_magnitude])
            raw_world_force = rot.apply(local_force)

            torque_body = np.array([
                self.torque_coeff_x * force_per_wheel,
                self.torque_coeff_y * force_per_wheel,
                self.torque_coeff_z * force_per_wheel
            ])

            torque_world = rotation_matrix @ torque_body

            # === 滑动窗口滤波 ===
            self.force_buffer.append(raw_world_force.copy())
            filtered_force = np.mean(self.force_buffer, axis=0)  # 计算窗口平均值

            # Clear old wrenches
            clear_entity = Entity()
            clear_entity.name = "base_link"
            clear_entity.type = 3  # LINK = 3
            clear_entity.id = 0
            self.clear_pub.publish(clear_entity)
            self.get_logger().info("Published clear wrench command")

            # 构造 EntityWrench 消息
            wrench = EntityWrench()
            wrench.header.stamp = self.get_clock().now().to_msg()
            wrench.header.frame_id = 'world'  # 力的参考系
            wrench.entity.name = "base_link"
            wrench.entity.type = 3  # LINK = 3
            wrench.wrench.force.x = float(round(filtered_force[0], 2))
            wrench.wrench.force.y = float(round(filtered_force[1], 2))
            wrench.wrench.force.z = float(round(filtered_force[2], 2))
            wrench.wrench.torque.x = float(torque_world[0])
            wrench.wrench.torque.y = float(torque_world[1])
            wrench.wrench.torque.z = float(torque_world[2])
            self.wrench_pub.publish(wrench)

        except TransformException as e:
            self.get_logger().warn(f"TF lookup failed: {e}")
        except Exception as e:
            self.get_logger().error(f"Unexpected error: {e}")


def main():
    rclpy.init()
    node = DownwardForceNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()# apply_downward_force.py
import rclpy
from rclpy.node import Node
from tf2_ros import Buffer
from tf2_msgs.msg import TFMessage
import numpy as np
from scipy.spatial.transform import Rotation as R
from ros_gz_interfaces.msg import EntityWrench
from ros_gz_interfaces.msg import Entity
from geometry_msgs.msg import Wrench, Vector3
from std_msgs.msg import Header
from tf2_ros import TransformException  
from collections import deque

class DownwardForceNode(Node):
    def __init__(self):
        super().__init__('downward_force_node')
        self.timer = self.create_timer(0.01, self.publish_force)
        self.force_magnitude = 150
        self.get_logger().info("Node started - timer created")
        self.first_call = True  # 标记首次调用
        self.tf_buffer = Buffer(cache_time=rclpy.duration.Duration(seconds=10.0))
        self.tf_sub = self.create_subscription(
            TFMessage,
            '/tf_fixed',
            self.tf_callback,
            100
        )

        # Publisher to ROS topic (bridge will forward to Gazebo)
        self.wrench_pub = self.create_publisher(
            EntityWrench,
            '/wrench_persistent',  # 必须与 bridge 配置一致，ros2中的话题名
            10
        )
        self.clear_pub = self.create_publisher(
            Entity,
            '/wrench_clear',  # ROS topic name
            10
        )

        # 力矩 = torque_coeff * force_per_wheel
        self.torque_coeff_x = 0.0  # 对称抵消
        self.torque_coeff_y = +0.11296  # 计算得出: -0.09213 -0.09213 + 0.07130
        self.torque_coeff_z = 0.0

         # === 滑动窗口滤波器 ===
        self.window_size = 10  # 窗口大小（5帧 ≈ 50ms @ 100Hz）
        self.force_buffer = deque(maxlen=self.window_size)

                # 初始化缓冲区
        initial_force = np.array([0.0, 0.0, -self.force_magnitude])
        for _ in range(self.window_size):
            self.force_buffer.append(initial_force.copy())

        self.get_logger().info(f"Downward force node initialized with moving window (size={self.window_size})")

        self.send_count = 0
        self.total_latency = 0.0
        self.get_logger().info("Downward force node initialized")
        self.get_logger().info("Downward force node started with ROS-Gazebo interface")
        self.get_logger().info("Using message: ros_gz_interfaces/msg/EntityWrench")

    def tf_callback(self, msg):
        """将 /tf_fixed 的 transforms 注入 buffer"""
        for transform in msg.transforms:
            if transform.header.stamp.sec == 0 and transform.header.stamp.nanosec == 0:
                transform.header.stamp = self.get_clock().now().to_msg()
            self.tf_buffer.set_transform(transform, "apply_downward_force_node")


    def publish_force(self):
        self.get_logger().info("publish_force() called")
        try:
            # 从 buffer 查找 wowbao/base_link 的变换
            trans = self.tf_buffer.lookup_transform(
                target_frame='world',
                source_frame='wowbao',  
                time=rclpy.time.Time(),
                timeout=rclpy.duration.Duration(seconds=0.1)
            )

            # 提取四元数并计算旋转
            q = trans.transform.rotation
            rot = R.from_quat([q.x, q.y, q.z, q.w])
            rotation_matrix = rot.as_matrix()

        # 计算总力（垂直向下）
            total_force_magnitude = self.force_magnitude  # 确保使用类属性
            force_per_wheel = total_force_magnitude / 3.0


            local_force = np.array([0.0, 0.0, -self.force_magnitude])
            raw_world_force = rot.apply(local_force)

            torque_body = np.array([
                self.torque_coeff_x * force_per_wheel,
                self.torque_coeff_y * force_per_wheel,
                self.torque_coeff_z * force_per_wheel
            ])

            torque_world = rotation_matrix @ torque_body

                        # === 滑动窗口滤波 ===
            self.force_buffer.append(raw_world_force.copy())
            filtered_force = np.mean(self.force_buffer, axis=0)  # 计算窗口平均值

        # === DEBUG 日志：显示关键计算结果 ===
            self.get_logger().debug(
                f"DEBUG - Force magnitude: {total_force_magnitude:.2f} N"
            )

            self.get_logger().debug(
                f"DEBUG - Torque body frame: [{torque_body[0]:.4f}, {torque_body[1]:.4f}, {torque_body[2]:.4f}]"
            )
            self.get_logger().debug(
                f"DEBUG - Torque world frame: [{torque_world[0]:.4f}, {torque_world[1]:.4f}, {torque_world[2]:.4f}]"
            )

            self.get_logger().debug(
                f"DEBUG - Rotation matrix:\n{rotation_matrix}"
            )
           
            self.get_logger().debug(
                f"DEBUG - Filtered force: [{filtered_force[0]:.3f}, {filtered_force[1]:.3f}, {filtered_force[2]:.3f}]"
            )

           #  Clear old wrenches
            clear_entity = Entity()
            clear_entity.name = "base_link"
            clear_entity.type = 3  # LINK = 3
            clear_entity.id = 0
            self.clear_pub.publish(clear_entity)
            self.get_logger().info("Published clear wrench command")

            # 构造 EntityWrench 消息
            wrench = EntityWrench()
            wrench.header.stamp = self.get_clock().now().to_msg()
            wrench.header.frame_id = 'world'  # 力的参考系
            wrench.entity.name = "base_link"
            wrench.entity.type = 3  # LINK = 3
            wrench.wrench.force.x = float(round(filtered_force[0], 2))
            wrench.wrench.force.y = float(round(filtered_force[1], 2))
            wrench.wrench.force.z = float(round(filtered_force[2], 2))
            wrench.wrench.torque.x = float(torque_world[0])
            wrench.wrench.torque.y = float(torque_world[1])
            wrench.wrench.torque.z = float(torque_world[2])
            self.wrench_pub.publish(wrench)
            self.get_logger().debug(
                f"Force applied: [{filtered_force[0]:.3f}, "
                f"{filtered_force[1]:.3f}, {filtered_force[2]:.3f}]"
            )


        except TransformException as e:
            self.get_logger().warn(f"TF lookup failed: {e}")
        except Exception as e:
            self.get_logger().error(f"Unexpected error: {e}")

def main():
    rclpy.init()
    node = DownwardForceNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()