#!/usr/bin/env python3
import math
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster


class OdomNode(Node):
    """Pure wheel odometry node from /joint_states.

    Publishes nav_msgs/Odometry with non-zero pose and twist covariances on
    /wheel_odom for fusion in robot_localization (ekf_filter_node).
    TF broadcasting (odom -> base_footprint) is disabled by default because the
    EKF owns that transform.
    """

    def __init__(self):
        super().__init__('odom_node')
        self.declare_parameter('wheel_radius', 0.05)
        self.declare_parameter('wheel_separation', 0.30)
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_footprint')
        self.declare_parameter('publish_tf', False)

        self.r = float(self.get_parameter('wheel_radius').value)
        self.L = float(self.get_parameter('wheel_separation').value)
        self.odom_frame = str(self.get_parameter('odom_frame').value)
        self.base_frame = str(self.get_parameter('base_frame').value)
        self.publish_tf = bool(self.get_parameter('publish_tf').value)

        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0
        self.prev_l = None
        self.prev_r = None
        self.prev_t = None
        self.last_log = self.get_clock().now()

        self.create_subscription(JointState, '/joint_states', self.joint_cb, 10)
        self.odom_pub = self.create_publisher(Odometry, '/wheel_odom', 10)
        self.tf_br = TransformBroadcaster(self) if self.publish_tf else None

        self.get_logger().info(
            f'Wheel Odom Node started (r={self.r} m, L={self.L} m, publish_tf={self.publish_tf})'
        )

    def joint_cb(self, msg: JointState):
        if 'left_wheel_joint' not in msg.name or 'right_wheel_joint' not in msg.name:
            return

        la = msg.position[msg.name.index('left_wheel_joint')]
        ra = msg.position[msg.name.index('right_wheel_joint')]
        st = (
            self.get_clock().now().to_msg()
            if (msg.header.stamp.sec == 0 and msg.header.stamp.nanosec == 0)
            else msg.header.stamp
        )
        t = st.sec + st.nanosec * 1e-9

        if self.prev_l is None:
            self.prev_l, self.prev_r, self.prev_t = la, ra, t
            return

        dt = t - self.prev_t
        if dt < 0.0:
            # Simulation time jumped backwards (e.g. Gazebo world reset)
            self.prev_l, self.prev_r, self.prev_t = la, ra, t
            return
        if dt == 0.0:
            return

        dl = (la - self.prev_l) * self.r
        dr = (ra - self.prev_r) * self.r
        dc = (dl + dr) / 2.0
        dth = (dr - dl) / self.L

        self.x += dc * math.cos(self.theta + dth / 2.0)
        self.y += dc * math.sin(self.theta + dth / 2.0)
        self.theta = math.atan2(math.sin(self.theta + dth), math.cos(self.theta + dth))

        vx = dc / dt
        vyaw = dth / dt
        self.prev_l, self.prev_r, self.prev_t = la, ra, t

        qz = math.sin(self.theta / 2.0)
        qw = math.cos(self.theta / 2.0)

        if self.tf_br is not None:
            tf = TransformStamped()
            tf.header.stamp = st
            tf.header.frame_id = self.odom_frame
            tf.child_frame_id = self.base_frame
            tf.transform.translation.x = self.x
            tf.transform.translation.y = self.y
            tf.transform.rotation.z = qz
            tf.transform.rotation.w = qw
            self.tf_br.sendTransform(tf)

        od = Odometry()
        od.header.stamp = st
        od.header.frame_id = self.odom_frame
        od.child_frame_id = self.base_frame

        od.pose.pose.position.x = self.x
        od.pose.pose.position.y = self.y
        od.pose.pose.orientation.z = qz
        od.pose.pose.orientation.w = qw

        od.twist.twist.linear.x = vx
        od.twist.twist.linear.y = 0.0
        od.twist.twist.angular.z = vyaw

        # 6x6 row-major covariances [x, y, z, roll, pitch, yaw]
        stationary = abs(vx) < 1e-4 and abs(vyaw) < 1e-4
        od.pose.covariance = [
            0.01, 0.0,  0.0, 0.0, 0.0, 0.0,
            0.0,  0.01, 0.0, 0.0, 0.0, 0.0,
            0.0,  0.0,  1e6, 0.0, 0.0, 0.0,
            0.0,  0.0,  0.0, 1e6, 0.0, 0.0,
            0.0,  0.0,  0.0, 0.0, 1e6, 0.0,
            0.0,  0.0,  0.0, 0.0, 0.0, 0.03,
        ]
        vx_var = 1e-4 if stationary else 0.005
        vy_var = 1e-4
        vyaw_var = 1e-3 if stationary else 0.02
        od.twist.covariance = [
            vx_var, 0.0,    0.0, 0.0, 0.0, 0.0,
            0.0,    vy_var, 0.0, 0.0, 0.0, 0.0,
            0.0,    0.0,    1e6, 0.0, 0.0, 0.0,
            0.0,    0.0,    0.0, 1e6, 0.0, 0.0,
            0.0,    0.0,    0.0, 0.0, 1e6, 0.0,
            0.0,    0.0,    0.0, 0.0, 0.0, vyaw_var,
        ]

        self.odom_pub.publish(od)

        now = self.get_clock().now()
        if (now - self.last_log).nanoseconds >= 500_000_000:
            self.get_logger().info(
                f'[Wheel] x:{self.x:+.3f}m y:{self.y:+.3f}m yaw:{math.degrees(self.theta):+.1f}deg '
                f'vx:{vx:+.3f}m/s wz:{vyaw:+.3f}rad/s'
            )
            self.last_log = now


def main(args=None):
    rclpy.init(args=args)
    node = OdomNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
