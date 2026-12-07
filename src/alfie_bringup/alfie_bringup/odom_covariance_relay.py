#!/usr/bin/env python3
"""
Odometry covariance relay.

``/alfie/low/odom`` (republished by master_low_status from the mecanum board's
MecanumState) carries an all-zero covariance. robot_localization
does not override message covariances, and a zero covariance reads as "infinitely
certain", which breaks the filter. This node subscribes to the raw ``/odom``, stamps
sensible diagonal covariances onto pose and twist, and republishes as ``low/odom_cov``
for the EKF to consume.

Only used on the EKF (``use_ekf:=true``) path. On the simple path the plain
``odom_tf_broadcaster`` consumes ``low/odom`` directly and this node is not needed.

It also relabels the twist frame: master_low_status says ``base_link``, but the
firmware's +x is the robot's forward, which is ``base_footprint`` in the URDF
(``base_link`` is the CAD frame, turned +90 deg). Left as ``base_link`` the EKF
would rotate the velocities a quarter turn: driving forward would read as strafing.

The twist yaw-rate variance is large (0.25) on purpose: the gyro owns yaw (the
base turns ~2x the commanded rate, see config/ekf.yaml); the wheels only hold
it if the IMU drops out. ``twist_scale`` (vx, vy, yaw rate) multiplies the
wheel twist before the EKF sees it: the residual that odom_check found on the
drive board's count-based firmware (2026-12-06, ODOM_DISTANCE_SCALE 1.95):
straight runs read 6 % long (tape 0.520 and 0.525 m against 0.557 and 0.554 m),
turns 2.5 % long (against the gyro, both directions). Strafing was not
measured and takes the forward figure. Fold these into the firmware's
constants if it is flashed again, and set this back to 1.0.
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

from nav_msgs.msg import Odometry


class OdomCovarianceRelay(Node):
    def __init__(self):
        super().__init__('odom_covariance_relay')

        self.declare_parameter('in_topic', '/alfie/low/odom')
        self.declare_parameter('out_topic', 'low/odom_cov')
        self.declare_parameter('child_frame', 'base_footprint')
        # Diagonal covariances for [x, y, z, roll, pitch, yaw].
        self.declare_parameter('pose_covariance_diagonal',
                               [0.05, 0.05, 1e6, 1e6, 1e6, 0.1])
        # Diagonal covariances for [vx, vy, vz, vroll, vpitch, vyaw].
        self.declare_parameter('twist_covariance_diagonal',
                               [0.001, 0.001, 1e6, 1e6, 1e6, 0.25])
        self.declare_parameter('twist_scale', [0.94, 0.94, 0.975])
        scale = list(
            self.get_parameter('twist_scale').get_parameter_value().double_array_value)
        self._scale = scale if len(scale) == 3 else [1.0, 1.0, 1.0]

        in_topic = self.get_parameter('in_topic').get_parameter_value().string_value
        out_topic = self.get_parameter('out_topic').get_parameter_value().string_value
        self.child_frame = self.get_parameter('child_frame').get_parameter_value().string_value
        self._pose_cov = self._diag6(
            self.get_parameter('pose_covariance_diagonal').get_parameter_value().double_array_value)
        self._twist_cov = self._diag6(
            self.get_parameter('twist_covariance_diagonal').get_parameter_value().double_array_value)

        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )
        # RELIABLE out: robot_localization subscribes RELIABLE, which never
        # matches a BEST_EFFORT publisher (a reliable publisher serves both).
        self.pub = self.create_publisher(
            Odometry, out_topic,
            QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                       history=HistoryPolicy.KEEP_LAST, depth=10))
        self.create_subscription(Odometry, in_topic, self._on_odom, qos)
        self.get_logger().info(f'odom_covariance_relay up: "{in_topic}" -> "{out_topic}"')

    @staticmethod
    def _diag6(vals):
        v = list(vals) if vals is not None else []
        if len(v) != 6:
            v = [0.05, 0.05, 1e6, 1e6, 1e6, 0.1]
        cov = [0.0] * 36
        for i in range(6):
            cov[i * 6 + i] = v[i]
        return cov

    def _on_odom(self, msg: Odometry):
        msg.pose.covariance = list(self._pose_cov)
        msg.twist.covariance = list(self._twist_cov)
        msg.twist.twist.linear.x *= self._scale[0]
        msg.twist.twist.linear.y *= self._scale[1]
        msg.twist.twist.angular.z *= self._scale[2]
        if self.child_frame:
            msg.child_frame_id = self.child_frame
        self.pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = OdomCovarianceRelay()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
