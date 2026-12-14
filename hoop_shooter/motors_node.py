#!/usr/bin/env python3
"""Simple open-loop drive motors node (same motor commands as basic_motors_and_sensors).

Subscribes: motor_command_left, motor_command_right (example_interfaces/Int32, -255..+255)
Each command goes straight to the motor driver with set_drive - no encoders, no PID.
If no command arrives for `watchdog_time` seconds, both motors are stopped.
"""
import rclpy
from example_interfaces.msg import Int32
from rclpy.node import Node

import qwiic_scmd


class Motors(Node):
    def __init__(self):
        super().__init__('motors')
        self.max_command = self.declare_parameter('max_command', 120).value
        self.watchdog_time = self.declare_parameter('watchdog_time', 0.5).value

        self.myMotors = qwiic_scmd.QwiicScmd()
        self.myMotors.begin()
        self.myMotors.set_drive(0, 0, 0)   # zero speed motor 0 (left)
        self.myMotors.set_drive(1, 0, 0)   # zero speed motor 1 (right)
        self.myMotors.enable()

        self.t_last = None
        self.create_subscription(Int32, 'motor_command_left', self.set_left, 1)
        self.create_subscription(Int32, 'motor_command_right', self.set_right, 1)
        self.create_timer(0.1, self.watchdog)

    def limit(self, command):
        return max(-self.max_command, min(self.max_command, int(command)))

    def set_left(self, msg_in):
        self.myMotors.set_drive(0, 0, self.limit(msg_in.data))
        self.t_last = self.get_clock().now()

    def set_right(self, msg_in):
        self.myMotors.set_drive(1, 0, self.limit(msg_in.data))
        self.t_last = self.get_clock().now()

    def watchdog(self):
        if self.t_last is not None and \
                (self.get_clock().now() - self.t_last).nanoseconds * 1e-9 > self.watchdog_time:
            self.myMotors.set_drive(0, 0, 0)
            self.myMotors.set_drive(1, 0, 0)
            self.t_last = None

    def stop_motors(self):
        self.myMotors.set_drive(0, 0, 0)
        self.myMotors.set_drive(1, 0, 0)
        self.myMotors.disable()


def main(args=None):
    rclpy.init(args=args)
    node = Motors()
    try:
        rclpy.spin(node)
    except BaseException:  # noqa: BLE001  (Ctrl-C or any error: stop the motors)
        pass
    finally:
        node.stop_motors()


if __name__ == '__main__':
    main()
