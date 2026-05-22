import sys
import termios
import tty
import select
import threading
from geometry_msgs.msg import Twist
import rclpy
from rclpy.node import Node

class KeyboardControl(Node):
    def __init__(self):
        super().__init__('keyboard_control')

        self.publisher_ = self.create_publisher(Twist, '/cmd_vel', 10)
        self.linear_speed = 0.5
        self.angular_speed = 1.0
        self.current_direction = 'stop'

        if sys.stdin.isatty():
            self.get_logger().info('TTY gefunden, Keyboard-Steuerung aktiv.')
            self.keyboard_thread = threading.Thread(target=self.read_keyboard, daemon=True)
            self.keyboard_thread.start()
        else:
            self.get_logger().error(
                'Keine TTY-Eingabe verfügbar (über ros2 launch gestartet). '
                'Starte dieses Node direkt im Terminal, z.B.: '
                '"ros2 run keyboard_control keyboard_control".'
            )

        self.get_logger().info(
            'Verwende w/s für vor/zurück, a/d für drehen, Leertaste/x für Stop, q zum Beenden'
        )
