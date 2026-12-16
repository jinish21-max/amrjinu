#!/usr/bin/env python3
import math
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool


class LidarNode(Node):
    def __init__(self):
        super().__init__('lidar_node')
        self.stop_distance = 0.50  # meters
        self.last_print_time = self.get_clock().now()

        self.scan_sub = self.create_subscription(
            LaserScan, '/scan', self.scan_callback, 10
        )
        self.obstacle_pub = self.create_publisher(Bool, '/obstacle_detected', 10)
        self.get_logger().info('LiDAR Node started! Subscribed to /scan...')

    def scan_callback(self, msg: LaserScan):
        front_ranges = []
        left_ranges = []
        right_ranges = []

        for i, r in enumerate(msg.ranges):
            if math.isnan(r) or math.isinf(r) or r < msg.range_min or r > msg.range_max:
                continue

            # Normalize ray angle to [-pi, +pi]
            raw_angle = msg.angle_min + i * msg.angle_increment
            angle = math.atan2(math.sin(raw_angle), math.cos(raw_angle))

            if -0.5236 <= angle <= 0.5236:        # Front: -30 deg to +30 deg
                front_ranges.append(r)
            elif 0.5236 < angle <= 2.0944:       # Left: +30 deg to +120 deg
                left_ranges.append(r)
            elif -2.0944 <= angle < -0.5236:     # Right: -120 deg to -30 deg
                right_ranges.append(r)

        min_front = min(front_ranges) if front_ranges else float('inf')
        min_left = min(left_ranges) if left_ranges else float('inf')
        min_right = min(right_ranges) if right_ranges else float('inf')

        obstacle_ahead = min_front < self.stop_distance
        obs_msg = Bool()
        obs_msg.data = obstacle_ahead
        self.obstacle_pub.publish(obs_msg)

        now = self.get_clock().now()
        if (now - self.last_print_time).nanoseconds >= 500_000_000:
            f_str = f'{min_front:.2f}m' if not math.isinf(min_front) else 'Clear'
            l_str = f'{min_left:.2f}m' if not math.isinf(min_left) else 'Clear'
            r_str = f'{min_right:.2f}m' if not math.isinf(min_right) else 'Clear'
            status = 'OBSTACLE AHEAD (<0.50m)!' if obstacle_ahead else 'PATH CLEAR'
            self.get_logger().info(
                f'Front: {f_str} | Left: {l_str} | Right: {r_str} -> {status}'
            )
            self.last_print_time = now


def main(args=None):
    rclpy.init(args=args)
    node = LidarNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()