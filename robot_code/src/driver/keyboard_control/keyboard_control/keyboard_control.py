import rclpy
from rclpy.node import Node
import sys
import termios
import tty
import select
import threading
from geometry_msgs.msg import Twist

class KeyboardControl(Node):
    def __init__(self):
        super().__init__('keyboard_control')

        # Publisher für cmd_vel
        self.publisher_ = self.create_publisher(Twist, '/cmd_vel', 10)

        # Geschwindigkeiten (anpassen nach Bedarf)
        self.linear_speed = 1.5     # m/s
        self.angular_speed = 2.0    # rad/s

        # Aktuelle Richtung (für Logging / Zustandslogik)
        self.current_direction = 'stop'

        # Thread für Tastatureingaben
        self.keyboard_thread = threading.Thread(target=self.read_keyboard)
        self.keyboard_thread.daemon = True
        self.keyboard_thread.start()

        self.get_logger().info('Keyboard Control Node gestartet')
        self.get_logger().info('Verwende w/s für vor/zurück, a/d für drehen, Leertaste/x für Stop, q zum Beenden')

    def read_keyboard(self):
        """Liest Tastatureingaben im separaten Thread"""
        while rclpy.ok():
            key = self.get_key()
            if key:
                self.get_logger().info(f"Taste erkannt: {repr(key)}")
                self.process_key(key)

    def get_key(self):
        """Liest eine einzelne Taste ohne Enter-Druck"""
        fd = sys.stdin.fileno()
        old_settings = termios.tcgetattr(fd)
        try:
            tty.setraw(fd)
            if select.select([sys.stdin], [], [], 0.1)[0]:
                key = sys.stdin.read(1)
                return key
        finally:
            termios.tcsetattr(fd, termios.TCSADRAIN, old_settings)
        return None

    def process_key(self, key):
        """Verarbeitet Tastatureingaben und publiziert Twist-Befehle"""
        direction = self.current_direction

        if key == 'w':
            direction = 'forward'
            self.get_logger().info('Vorwärts')
        elif key == 's':
            direction = 'backward'
            self.get_logger().info('Rückwärts')
        elif key == 'a':
            direction = 'left'
            self.get_logger().info('Links drehen')
        elif key == 'd':
            direction = 'right'
            self.get_logger().info('Rechts drehen')
        elif key == ' ' or key == 'x':
            direction = 'stop'
            self.get_logger().info('Stop')
        elif key == 'q':
            self.get_logger().info('Beende Node...')
            # Stop-Befehl senden bevor wir beenden
            self.publish_cmd_vel('stop')
            rclpy.shutdown()
            return
        else:
            # Unrelevante Taste: nichts tun
            return

        # Nur publizieren, wenn sich die Richtung geändert hat
        if direction != self.current_direction:
            self.current_direction = direction
            self.publish_cmd_vel(direction)

    def publish_cmd_vel(self, direction):
        """Publiziert Twist basierend auf der gewünschten Bewegung"""
        twist = Twist()

        if direction == 'forward':
            twist.linear.x = self.linear_speed
            twist.angular.z = 0.0
        elif direction == 'backward':
            twist.linear.x = -self.linear_speed
            twist.angular.z = 0.0
        elif direction == 'left':
            twist.linear.x = 0.0
            twist.angular.z = self.angular_speed
        elif direction == 'right':
            twist.linear.x = 0.0
            twist.angular.z = -self.angular_speed
        else:  # stop
            twist.linear.x = 0.0
            twist.angular.z = 0.0

        self.publisher_.publish(twist)
        self.get_logger().debug(f'cmd_vel für {direction} gesendet: '
                                f'linear.x={twist.linear.x}, angular.z={twist.angular.z}')

def main(args=None):
    rclpy.init(args=args)

    node = KeyboardControl()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        # Auf Nummer sicher gehen: Stop senden
        node.publish_cmd_vel('stop')
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
