#!/usr/bin/env python3
"""Drive straight to the calibrated shooting distance from the hoop, then shoot.

The robot is assumed to be placed already pointing at the hoop. The hoop distance is
the closest lidar return straight ahead (topic `closest_point`). The shooting
distance is read from `target_file` (see calibrate_node).

Driving is open loop: each motor gets a fixed, slow command (no encoders, no speed
control; the two commands differ slightly to cancel the robot's veer) and the robot never turns. The lidar only decides when to stop:

  1. stand still and measure the distance,
  2. far from the spot: drive slowly toward it and stop when the lidar distance
     reaches the shooting distance;
     close to the spot: give the motors one short timed nudge,
  3. measure again; repeat until inside tolerance, then call `launcher/launch`.

Subscribes: closest_point (geometry_msgs/PointStamped)
Publishes:  motor_command_left, motor_command_right (example_interfaces/Int32, -255..255),
            hoop_shooter/state (std_msgs/String)
Services:   hoop_shooter/start, hoop_shooter/stop (std_srvs/Trigger)
"""
import math
import statistics

import rclpy
import yaml
from example_interfaces.msg import Int32
from geometry_msgs.msg import PointStamped
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import Trigger


class HoopShooter(Node):
    def __init__(self):
        super().__init__('hoop_shooter')
        p = self.declare_parameter
        self.target_file = p('target_file', '/home/pi/hoop_target.yaml').value
        self.auto_start = p('auto_start', True).value
        self.start_delay = p('start_delay', 3.0).value
        self.dry_run = p('dry_run', False).value
        self.allow_motion = p('allow_motion', True).value
        self.reset_arm = p('reset_arm_after_shot', True).value
        self.tolerance = p('range_tolerance', 0.015).value
        self.max_range = p('max_range', 3.0).value
        self.settle_time = p('settle_time', 0.8).value
        self.measure_time = p('measure_time', 0.7).value
        # Open-loop motor commands (0..255). They are hardcoded slightly different because
        # with equal commands the robot veers left: the left wheel gets more to compensate.
        self.left_command = p('left_command', 120).value
        self.right_command = p('right_command', 120).value
        # Backward has its own pair: with the forward values the robot turns left when reversing.
        self.back_left_command = p('back_left_command', 93).value
        self.back_right_command = p('back_right_command', 100).value
        self.left_sign = p('left_motor_sign', 1).value           # sign that drives forward
        self.right_sign = p('right_motor_sign', 1).value
        self.stop_lead = p('stop_lead', 0.075).value              # m, stop this early (lidar lag + coasting)
        self.nudge_below = p('nudge_below', 0.05).value          # m, errors smaller than this get a timed nudge
        self.nudge_speed = p('nudge_speed', 0.13).value          # m/s, rough speed while driving
        self.max_drive_time = p('max_drive_time', 30.0).value    # s per drive
        self.max_moves = p('max_moves', 15).value
        self.timeout = p('timeout', 90.0).value

        self.pub_left = self.create_publisher(Int32, 'motor_command_left', 1)
        self.pub_right = self.create_publisher(Int32, 'motor_command_right', 1)
        self.pub_state = self.create_publisher(String, 'hoop_shooter/state', 1)
        self.create_subscription(PointStamped, 'closest_point', self.on_point, 10)
        self.cli_launch = self.create_client(Trigger, 'launcher/launch')
        self.cli_back = self.create_client(Trigger, 'launcher/move_back')
        self.create_service(Trigger, 'hoop_shooter/start', self.on_start)
        self.create_service(Trigger, 'hoop_shooter/stop', self.on_stop)

        self.state = 'IDLE'
        self.t_state = self.now()
        self.t_run = self.now()
        self.samples = []           # (time, range) while measuring
        self.range = None           # latest lidar distance
        self.t_range = None
        self.future = None
        self.moves = 0

        self.create_timer(0.05, self.tick)
        if self.auto_start:
            self.begin()
        else:
            self.get_logger().info('Waiting for the hoop_shooter/start service.')

    # ------------------------------------------------------------------ helpers
    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def set_state(self, state, message=None):
        self.state = state
        self.t_state = self.now()
        self.pub_state.publish(String(data=state))
        if message:
            self.get_logger().info(message)

    def fail(self, message):
        self.drive(0)
        self.state = 'FAILED'
        self.pub_state.publish(String(data='FAILED'))
        self.get_logger().error(message + '  (call hoop_shooter/start to try again)')

    def drive(self, direction):
        """direction: +1 forward, -1 backward, 0 stop."""
        if not self.allow_motion:
            direction = 0
        left = self.left_command if direction >= 0 else self.back_left_command
        right = self.right_command if direction >= 0 else self.back_right_command
        self.pub_left.publish(Int32(data=int(self.left_sign * left * direction)))
        self.pub_right.publish(Int32(data=int(self.right_sign * right * direction)))

    def begin(self):
        try:
            with open(self.target_file) as f:
                self.target = float(yaml.safe_load(f)['range_m'])
        except Exception as e:  # noqa: BLE001
            self.fail(f'Cannot read the shooting distance from {self.target_file}: {e}. '
                      'Run: ros2 launch hoop_shooter calibrate.launch.py')
            return
        self.moves = 0
        self.t_run = self.now()
        self.set_state('WAIT_LIDAR', f'Target: hoop {self.target:.3f} m straight ahead. '
                                     'Waiting for the lidar...')

    # ---------------------------------------------------------------- callbacks
    def on_start(self, request, response):
        if self.state in ('IDLE', 'DONE', 'FAILED'):
            self.begin()
            response.success, response.message = True, 'Started.'
        else:
            response.success, response.message = False, f'Already running ({self.state}).'
        return response

    def on_stop(self, request, response):
        self.drive(0)
        self.set_state('IDLE', 'Stopped by request.')
        response.success, response.message = True, 'Stopped.'
        return response

    def on_point(self, msg):
        self.range = math.hypot(msg.point.x, msg.point.y)
        self.t_range = self.now()
        if self.state == 'MEASURE':
            self.samples.append((self.t_range, self.range))

    # ------------------------------------------------------------ state machine
    def tick(self):
        t = self.now()
        t_in = t - self.t_state
        if self.state in ('IDLE', 'DONE', 'FAILED'):
            return
        if self.state in ('WAIT_LIDAR', 'MEASURE', 'DRIVE', 'NUDGE') and t - self.t_run > self.timeout:
            self.fail(f'Not at the shooting distance after {self.timeout:.0f} s - giving up.')
            return

        if self.state == 'WAIT_LIDAR':
            self.drive(0)
            if self.range is not None and t_in >= self.start_delay:
                self.start_measure()
            elif t_in > self.start_delay + 10.0:
                self.fail('No lidar data on closest_point.')

        elif self.state == 'MEASURE':
            self.drive(0)
            if t_in >= self.settle_time + self.measure_time:
                fresh = [r for ts, r in self.samples if ts >= self.t_state + self.settle_time]
                if len(fresh) >= 3:
                    self.decide(statistics.median(fresh))
                elif t_in > self.settle_time + self.measure_time + 3.0:
                    self.fail('Lost the lidar data (nothing detected straight ahead).')

        elif self.state == 'DRIVE':
            # Open-loop drive at a fixed command; the lidar only says when to stop.
            if t - self.t_range > 1.0:
                self.fail('Lidar data stopped arriving while driving - stopping.')
            elif self.move_dir * (self.range - self.target) <= self.stop_lead:
                self.drive(0)
                self.start_measure()
            elif self.move_dir * (self.range - self.move_start_range) > 0.10:
                self.fail(f'The hoop distance jumped from {self.move_start_range:.2f} m to '
                          f'{self.range:.2f} m - the robot is turning or driving the wrong way. '
                          'If it spun on the spot, flip one of left_motor_sign / right_motor_sign; '
                          'if it backed away, flip both.')
            elif t_in > self.max_drive_time:
                self.fail(f'Still not there after driving {self.max_drive_time:.0f} s - is the robot '
                          'moving? If not, raise left_command and right_command.')
            else:
                self.drive(self.move_dir)

        elif self.state == 'NUDGE':
            # Short timed push, no feedback at all.
            if t_in >= self.nudge_time:
                self.drive(0)
                self.start_measure()
            else:
                self.drive(self.move_dir)

        elif self.state == 'SHOOT':
            if self.future is None:
                if not self.cli_launch.wait_for_service(timeout_sec=0.0):
                    if t_in > 5.0:
                        self.fail('launcher/launch service is not available.')
                    return
                self.future = self.cli_launch.call_async(Trigger.Request())
            elif self.future.done():
                result, self.future = self.future.result(), None
                if result is None or not result.success:
                    self.fail('Launch failed: ' + (result.message if result else 'no response'))
                elif self.reset_arm:
                    self.set_state('RESET_WAIT', 'Shot fired: ' + result.message)
                else:
                    self.set_state('DONE', 'Shot fired: ' + result.message)

        elif self.state == 'RESET_WAIT':
            if t_in > 2.0:
                self.future = self.cli_back.call_async(Trigger.Request())
                self.set_state('RESET_ARM')

        elif self.state == 'RESET_ARM':
            if self.future.done() or t_in > 10.0:
                self.future = None
                self.set_state('DONE', 'Arm is back at the loading position. '
                                       'Call hoop_shooter/start to go again.')

    def start_measure(self):
        self.samples = []
        self.set_state('MEASURE')

    def decide(self, rng):
        err = rng - self.target                         # + = too far away
        self.get_logger().info(f'Hoop is {rng:.3f} m ahead  ->  distance error {err * 100:+.1f} cm')
        if rng > self.max_range:
            self.fail(f'Nothing closer than {rng:.2f} m straight ahead (more than max_range) - '
                      'no hoop in sight.')
            return
        if abs(err) <= self.tolerance:
            if self.dry_run:
                self.set_state('DONE', 'At the shooting distance (dry run - not launching).')
            else:
                self.future = None
                self.set_state('SHOOT', 'At the shooting distance - launching.')
            return
        if not self.allow_motion:
            self.set_state('DONE', 'Not at the shooting distance, and allow_motion is false.')
            return
        if self.moves >= self.max_moves:
            self.fail(f'Still not at the shooting distance after {self.moves} moves - giving up.')
            return

        self.moves += 1
        self.move_dir = 1 if err > 0 else -1
        self.move_start_range = rng
        way = 'forward' if err > 0 else 'backward'
        if abs(err) > self.nudge_below:
            self.set_state('DRIVE', f'Move {self.moves}: driving {way} until the hoop is '
                                    f'{self.target:.3f} m away')
        else:
            self.nudge_time = max(0.1, min(1.0, abs(err) / self.nudge_speed))
            self.set_state('NUDGE', f'Move {self.moves}: {way} nudge for {self.nudge_time:.2f} s')


def main(args=None):
    rclpy.init(args=args)
    node = HoopShooter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.drive(0)


if __name__ == '__main__':
    main()
