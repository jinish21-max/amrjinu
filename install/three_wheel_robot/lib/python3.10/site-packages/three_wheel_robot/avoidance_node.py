#!/usr/bin/env python3
import math
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist


class AvoidanceNode(Node):
    def __init__(self):
        super().__init__('avoidance_node')
        self.declare_parameter('stop_distance', 0.65)
        self.declare_parameter('forward_speed', 0.18)
        self.declare_parameter('turn_speed', 0.60)
        self.stop_dist = self.get_parameter('stop_distance').value
        self.fwd_speed = self.get_parameter('forward_speed').value
        self.turn_speed = self.get_parameter('turn_speed').value
        self.turn_dir = None
        self.last_log = self.get_clock().now()
        self.create_subscription(LaserScan, '/scan', self.scan_cb, 10)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.get_logger().info(f'Avoidance Node active (threshold={self.stop_dist} m)')

    def scan_cb(self, msg: LaserScan):
        front, left, right = [], [], []
        for i, r in enumerate(msg.ranges):
            if math.isnan(r) or math.isinf(r) or not (msg.range_min <= r <= msg.range_max):
                continue
            a = math.atan2(math.sin(msg.angle_min + i * msg.angle_increment),
                           math.cos(msg.angle_min + i * msg.angle_increment))
            if -0.5236 <= a <= 0.5236:
                front.append(r)
            elif 0.5236 < a <= 2.0944:
                left.append(r)
            elif -2.0944 <= a < -0.5236:
                right.append(r)

        mf = min(front) if front else float('inf')
        ml = min(left) if left else float('inf')
        mr = min(right) if right else float('inf')
        limit = self.stop_dist + (0.15 if self.turn_dir else 0.0)

        cmd = Twist()
        if mf < limit:
            if self.turn_dir is None:
                self.turn_dir = 'LEFT' if ml >= mr else 'RIGHT'
            cmd.angular.z = self.turn_speed if self.turn_dir == 'LEFT' else -self.turn_speed
            state = f'AVOID -> Turn {self.turn_dir}'
        else:
            self.turn_dir = None
            cmd.linear.x = self.fwd_speed
            state = f'CLEAR -> Forward ({self.fwd_speed:.2f} m/s)'
        self.cmd_pub.publish(cmd)

        now = self.get_clock().now()
        if (now - self.last_log).nanoseconds >= 500_000_000:
            self.get_logger().info(f'F:{mf:.2f}m | L:{ml:.2f}m | R:{mr:.2f}m | {state}')
            self.last_log = now


def main(args=None):
    rclpy.init(args=args)
    node = AvoidanceNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.cmd_pub.publish(Twist())
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
