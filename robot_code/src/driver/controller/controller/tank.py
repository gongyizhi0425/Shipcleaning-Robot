#!/usr/bin/python3
# coding=utf8
# 差分驱动底盘运动学(Differential drive chassis kinematic)
import math
from ros_robot_controller_msgs.msg import MotorState, MotorsState

class TankChassis:
    def __init__(self, wheel_separation, wheel_diameter):
        self.wheel_separation = wheel_separation  # 左右轮距(distance between left and right wheels)
        self.wheel_diameter = wheel_diameter      # 轮子直径(wheel diameter)

    def speed_covert(self, speed):
        """
        covert speed m/s to rps/s
        :param speed:
        :return:
        """
        # distance / circumference = rotations per second
        return speed / (math.pi * self.wheel_diameter)

    def set_velocity(self, linear_x, linear_y, angular_z):
        """
        Differential drive kinematics
        :param linear_x: forward speed (m/s)
        :param linear_y: lateral speed (not used in differential drive)
        :param angular_z: angular speed (rad/s)
        :return: MotorsState message
        """
        # Differential drive formulas:
        # v_left = linear_x - (angular_z * wheel_separation) / 2
        # v_right = linear_x + (angular_z * wheel_separation) / 2
        
        v_left = - linear_x + (angular_z * self.wheel_separation) / 2
        v_right = linear_x + (angular_z * self.wheel_separation) / 2
        
        # Convert to RPS
        v_left_rps = self.speed_covert(v_left)
        v_right_rps = self.speed_covert(v_right)
        
        data = []
        
        # Left motor (typically ID 1)
        msg_left = MotorState()
        msg_left.id = 1
        msg_left.rps = float(v_left_rps)
        data.append(msg_left)
        
        # Right motor (typically ID 3)  
        msg_right = MotorState()
        msg_right.id = 3
        msg_right.rps = float(v_right_rps)
        data.append(msg_right)

        msg = MotorsState()
        msg.data = data
        return msg