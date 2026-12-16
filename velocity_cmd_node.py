#!/usr/bin/env python3
import threading
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool


class VelocityCmdNode(Node):
    def __init__(self):
        super().__init__('velocity_cmd_node')
        self.publisher = self.create_publisher(Twist, '/cmd_vel', 10)
        self.obstacle_sub = self.create_subscription(
            Bool, '/obstacle_detected', self.obstacle_callback, 10
        )
        self.linear_x = 0.0
        self.angular_z = 0.0
        self.obstacle_ahead = False
        self.timer = self.create_timer(0.1, self.publish_velocity)

    def obstacle_callback(self, msg: Bool):
        if msg.data and not self.obstacle_ahead and self.linear_x > 0.0:
            print('\n[LiDAR Safety] Obstacle within 0.50m! Stopping forward motion.')
        self.obstacle_ahead = msg.data

    def publish_velocity(self):
        msg = Twist()
        # Block only forward motion if LiDAR detects an obstacle ahead
        if self.obstacle_ahead and self.linear_x > 0.0:
            msg.linear.x = 0.0
        else:
            msg.linear.x = self.linear_x
        msg.angular.z = self.angular_z
        self.publisher.publish(msg)

    def set_velocity(self, linear_x: float, angular_z: float):
        self.linear_x = linear_x
        self.angular_z = angular_z
        self.publish_velocity()


def main(args=None):
    rclpy.init(args=args)
    node = VelocityCmdNode()

    spin_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin_thread.start()

    print("""
=============================================
  THREE-WHEELER VELOCITY + LIDAR CONTROLLER
=============================================
  Type a command and press Enter:
    forward   -> Move forward  (+0.1 m/s, auto-stops at 0.50m)
    backward  -> Move backward (-0.1 m/s)
    left      -> Turn left     (+0.5 rad/s)
    right     -> Turn right    (-0.5 rad/s)
    stop      -> Stop robot    (0.0 m/s)
    quit      -> Stop & exit program
=============================================
""")

    try:
        while rclpy.ok():
            cmd = input('Enter command (forward/backward/left/right/stop/quit): ').strip().lower()

            if cmd == 'forward':
                node.set_velocity(0.1, 0.0)
                print('-> Moving FORWARD at 0.1 m/s')
            elif cmd == 'backward':
                node.set_velocity(-0.1, 0.0)
                print('-> Moving BACKWARD at 0.1 m/s')
            elif cmd == 'left':
                node.set_velocity(0.0, 0.5)
                print('-> Turning LEFT at 0.5 rad/s')
            elif cmd == 'right':
                node.set_velocity(0.0, -0.5)
                print('-> Turning RIGHT at 0.5 rad/s')
            elif cmd == 'stop':
                node.set_velocity(0.0, 0.0)
                print('-> Robot STOPPED')
            elif cmd in ('quit', 'exit'):
                node.set_velocity(0.0, 0.0)
                print('-> Stopping robot and exiting...')
                break
            else:
                print('Invalid command! Please type: forward, backward, left, right, stop, or quit.')
    except (KeyboardInterrupt, EOFError):
        pass
    finally:
        node.set_velocity(0.0, 0.0)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()