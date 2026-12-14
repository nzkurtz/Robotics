#!/usr/bin/env python3
"""Record the distance to the hoop (closest lidar return straight ahead) as the shooting distance.

Put the robot where the shot goes in, pointing at the hoop, then run:
    ros2 launch hoop_shooter calibrate.launch.py
"""
import math
import statistics

import rclpy
import yaml
from geometry_msgs.msg import PointStamped
from rclpy.node import Node


class Calibrate(Node):
    def __init__(self):
        super().__init__('hoop_calibrate')
        self.target_file = self.declare_parameter('target_file', '/home/pi/hoop_target.yaml').value
        self.warmup = self.declare_parameter('warmup', 3.0).value
        self.n_samples = self.declare_parameter('samples', 40).value
        self.samples = []
        self.t_first = None
        self.done = False
        self.create_subscription(PointStamped, 'closest_point', self.on_point, 10)
        self.get_logger().info('Waiting for the lidar...')

    def on_point(self, msg):
        now = self.get_clock().now().nanoseconds * 1e-9
        if self.t_first is None:
            self.t_first = now
        if self.done or now - self.t_first < self.warmup:
            return
        self.samples.append((math.hypot(msg.point.x, msg.point.y),
                             math.atan2(msg.point.y, msg.point.x)))
        if len(self.samples) >= self.n_samples:
            rng = statistics.median(r for r, _ in self.samples)
            bearing = math.atan2(sum(math.sin(b) for _, b in self.samples),
                                 sum(math.cos(b) for _, b in self.samples))
            spread = max(r for r, _ in self.samples) - min(r for r, _ in self.samples)
            with open(self.target_file, 'w') as f:
                f.write('# Distance to the hoop, straight ahead, from which the shot goes in.\n'
                        '# Written by: ros2 launch hoop_shooter calibrate.launch.py\n')
                yaml.safe_dump({'range_m': round(rng, 4)}, f)
            self.get_logger().info(
                f'Saved shooting distance to {self.target_file}: {rng:.3f} m '
                f'(seen at {math.degrees(bearing):.1f} deg, spread {spread * 1000:.0f} mm)')
            if spread > 0.03:
                self.get_logger().warn('Readings varied a lot - was something moving near the robot?')
            self.done = True


def main(args=None):
    rclpy.init(args=args)
    node = Calibrate()
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.2)
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
