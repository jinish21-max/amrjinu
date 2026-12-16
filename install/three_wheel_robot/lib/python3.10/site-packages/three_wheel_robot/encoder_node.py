#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64


class EncoderNode(Node):
    def __init__(self):
        super().__init__('encoder_node')

        # Matches wheel_radius default (0.05 m) in robot.urdf.xacro
        self.wheel_radius = 0.05

        self.prev_left = None
        self.prev_right = None
        self.total_distance = 0.0     # Total distance travelled (m)
        self.net_displacement = 0.0   # Forward (+) / Backward (-) net distance (m)
        self.last_print_time = self.get_clock().now()

        self.subscription = self.create_subscription(
            JointState,
            '/joint_states',
            self.joint_state_callback,
            10
        )
        self.distance_pub = self.create_publisher(Float64, '/distance_travelled', 10)
        self.get_logger().info('Encoder Node started! Listening to /joint_states...')

    def joint_state_callback(self, msg: JointState):
        if 'left_wheel_joint' not in msg.name or 'right_wheel_joint' not in msg.name:
            return

        left_idx = msg.name.index('left_wheel_joint')
        right_idx = msg.name.index('right_wheel_joint')

        left_angle = msg.position[left_idx]    # radians
        right_angle = msg.position[right_idx]  # radians

        if self.prev_left is None or self.prev_right is None:
            self.prev_left = left_angle
            self.prev_right = right_angle
            return

        # Distance = wheel_radius * change_in_angle
        d_left = (left_angle - self.prev_left) * self.wheel_radius
        d_right = (right_angle - self.prev_right) * self.wheel_radius
        d_center = (d_left + d_right) / 2.0

        self.total_distance += abs(d_center)
        self.net_displacement += d_center

        self.prev_left = left_angle
        self.prev_right = right_angle

        # Publish total distance on /distance_travelled
        dist_msg = Float64()
        dist_msg.data = self.total_distance
        self.distance_pub.publish(dist_msg)

        # Print status every 0.5 seconds
        now = self.get_clock().now()
        if (now - self.last_print_time).nanoseconds >= 500_000_000:
            self.get_logger().info(
                f'Total Distance: {self.total_distance:.3f} m | '
                f'Net Displacement: {self.net_displacement:+.3f} m'
            )
            self.last_print_time = now


def main(args=None):
    rclpy.init(args=args)
    node = EncoderNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()