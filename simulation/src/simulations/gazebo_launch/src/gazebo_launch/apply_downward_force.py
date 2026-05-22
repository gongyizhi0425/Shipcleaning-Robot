# apply_fixed_force.py
import rclpy
from rclpy.node import Node
from ros_gz_interfaces.msg import EntityWrench, Entity


class FixedForceNode(Node):
    def __init__(self):
        super().__init__('fixed_force_node')
        
        # Parameters
        self.force_y = -200.0  # Force in world frame: [Fx, Fy, Fz] = [0, -20, 0]
        self.link_name = 'base_link'
        self.model_name = 'wowbao'

        # Publishers
        self.wrench_pub = self.create_publisher(EntityWrench, '/wrench_persistent', 10)
        self.clear_pub = self.create_publisher(Entity, '/wrench_clear', 10)

        # Timer to publish once after a short delay (ensures publishers are ready)
        self.timer = self.create_timer(0.1, self.publish_once)  # 100ms delay

        self.get_logger().info("Fixed force node started — will apply persistent force once.")

    def publish_once(self):
        # Step 1: Clear existing wrenches on the link
        clear_entity = Entity()
        clear_entity.name = self.link_name
        clear_entity.type = 3  # LINK = 3
        clear_entity.id = 0
        self.clear_pub.publish(clear_entity)
        self.get_logger().info("Published clear wrench command for '%s'." % self.link_name)

        # Step 2: Apply persistent wrench in WORLD frame
        wrench = EntityWrench()
        wrench.header.stamp = self.get_clock().now().to_msg()
        wrench.header.frame_id = 'world'
        wrench.entity.name = self.link_name
        wrench.entity.type = 3  # LINK
        wrench.wrench.force.x = 0.0
        wrench.wrench.force.y = float(self.force_y)
        wrench.wrench.force.z = 0.0
        wrench.wrench.torque.x = 0.0
        wrench.wrench.torque.y = 0.0
        wrench.wrench.torque.z = 0.0

        self.wrench_pub.publish(wrench)
        self.get_logger().info(f"Persistent force [0, {self.force_y}, 0] applied in world frame.")

        # Cancel the timer so it doesn't fire again
        self.timer.cancel()
        self.get_logger().info("Force applied once — node will remain active but idle.")


def main():
    rclpy.init()
    node = FixedForceNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()