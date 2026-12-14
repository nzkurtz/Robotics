#!/usr/bin/env python3
"""Ball launcher: owns the LX-225 servo (through the bus servo controller board).

Services (std_srvs/Trigger):
  launcher/launch     swing the arm forward from the start position
  launcher/move_back  slowly return the arm to the start position for loading
"""
import time

import rclpy
from rclpy.node import Node
from std_srvs.srv import Trigger

from lx225_servo.bus_servo_controller import BusServoController


class Launcher(Node):
    def __init__(self):
        super().__init__('launcher')
        self.servo_id = self.declare_parameter('servo_id', 5).value
        self.start = self.declare_parameter('start_position', 700).value
        self.swing = self.declare_parameter('swing', 67).value
        self.swing_time_ms = self.declare_parameter('swing_time_ms', 150).value
        self.start_tol = self.declare_parameter('start_tolerance', 15).value
        self.back_time_ms = self.declare_parameter('move_back_time_ms', 2000).value

        self.board = BusServoController()
        self.board.timeout = 1.0
        self.get_logger().info(f'Connected to servo board via {self.board.description}')

        self.create_service(Trigger, 'launcher/launch', self.on_launch)
        self.create_service(Trigger, 'launcher/move_back', self.on_move_back)

    def read_position(self):
        for _ in range(5):
            pos = self.board.read_positions([self.servo_id]).get(self.servo_id)
            if pos is not None:
                return pos
            time.sleep(0.3)
        return None

    def on_launch(self, request, response):
        pos = self.read_position()
        if pos is None:
            response.success, response.message = False, 'Servo did not answer - not firing.'
        elif abs(pos - self.start) > self.start_tol:
            response.success = False
            response.message = (f'Arm is at {pos}, not at the start position ({self.start}) - '
                                'not firing. Call launcher/move_back first.')
        else:
            swing_time = int(self.get_parameter('swing_time_ms').value)
            time.sleep(1.0)              # the board drops a move sent right after a read
            self.board.move({self.servo_id: pos + self.swing}, swing_time)
            time.sleep(swing_time / 1000 + 0.5)   # do not read during the swing
            response.success = True
            response.message = f'Fired over {swing_time} ms: {pos} -> {self.read_position()}'
        self.get_logger().info(response.message)
        return response

    def on_move_back(self, request, response):
        pos = self.read_position()
        if pos is None:
            response.success, response.message = False, 'Servo did not answer - not moving.'
        else:
            time.sleep(1.0)
            self.board.move({self.servo_id: self.start}, self.back_time_ms)
            time.sleep(self.back_time_ms / 1000 + 0.8)
            response.success = True
            response.message = f'Moved back: {pos} -> {self.read_position()}'
        self.get_logger().info(response.message)
        return response


def main(args=None):
    rclpy.init(args=args)
    node = Launcher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.board.close()


if __name__ == '__main__':
    main()
