#!/usr/bin/env python3
"""
BNO085 IMU bridge.

The BNO085 (SparkFun BNO08x) is statically mounted at the top of the neck (it does
NOT move with the head) and reaches ROS today only as an ``ImuState`` field inside the
``low/backstate`` (``alfie_msgs/BackState``) telemetry message. Isaac ROS cuVSLAM and
``robot_localization`` both want a clean, standalone ``sensor_msgs/Imu`` at a defined
frame with populated covariances.

This node subscribes to ``low/backstate``, converts ``back_state.imu`` into a proper
``sensor_msgs/Imu``, and republishes it on ``imu`` (``/alfie/imu`` under the namespace).

Frame: the IMU is rigid to the torso/base, so ``imu_link`` is defined to coincide with
the sensor's physical axes; the URDF places ``imu_link`` relative to ``base_link`` with
the real mounting pose. No axis re-mapping is applied here.

Covariances: firmware sends none, so we stamp fixed diagonal covariances from
parameters (tune per fusion needs). A negative orientation covariance[0] can be set to
signal "no absolute orientation" to consumers that honor that convention.

No data: when the back board has no BNO085 data (the sensor did not start, or
stopped answering) it sends the IMU block all-zero. Those samples are not
republished. Until 2026-12-09 they were, so the EKF (which takes its yaw rate
from this topic and from wheel odometry) fused "yaw rate exactly 0" with the
gyro's tight covariance while the robot was turning. With nothing on ``imu``
the EKF runs on wheel odometry alone, which is what is actually known.
"""

import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from alfie_bringup.spin import spin

from alfie_msgs.msg import BackState
from sensor_msgs.msg import Imu


def imu_valid(g) -> bool:
    """False for the all-zero block the back board sends without BNO085 data.

    A real sample has a unit quaternion and, with gravity in it, a non-zero
    acceleration."""
    n = (g.orientation_x ** 2 + g.orientation_y ** 2
         + g.orientation_z ** 2 + g.orientation_w ** 2)
    return 0.5 < n < 1.5 and any((g.linear_acceleration_x,
                                  g.linear_acceleration_y,
                                  g.linear_acceleration_z))


class ImuBridge(Node):
    def __init__(self):
        super().__init__('imu_bridge')

        self.declare_parameter('backstate_topic', 'low/backstate')
        self.declare_parameter('imu_topic', 'imu')
        self.declare_parameter('frame_id', 'imu_link')
        # Diagonal covariances (x, y, z). Defaults are rough BNO085-class values;
        # tune against the EKF / cuVSLAM. Use -1.0 for orientation[0] to mark the
        # orientation as unavailable to fusion.
        self.declare_parameter('orientation_covariance', [0.0025, 0.0025, 0.0025])
        self.declare_parameter('angular_velocity_covariance', [0.0004, 0.0004, 0.0004])
        self.declare_parameter('linear_acceleration_covariance', [0.04, 0.04, 0.04])
        # This BNO085's gyro reads low about z: measured 2026-12-08 against the
        # camera over 5 turns in place (0.3 and 0.6 rad/s, both directions), the
        # chip's fused heading came out 0.46 to 0.51 % short of the real turn,
        # the same at both speeds. Uncorrected, the first house map's heading
        # was 52 deg off after 34 net turns. Only z was measured; x and y pass
        # through as they are.
        self.declare_parameter('yaw_rate_scale', 1.0048)

        self.frame_id = self.get_parameter('frame_id').get_parameter_value().string_value
        backstate_topic = self.get_parameter('backstate_topic').get_parameter_value().string_value
        imu_topic = self.get_parameter('imu_topic').get_parameter_value().string_value

        self._orient_cov = self._diag(
            self.get_parameter('orientation_covariance').get_parameter_value().double_array_value)
        self._ang_cov = self._diag(
            self.get_parameter('angular_velocity_covariance').get_parameter_value().double_array_value)
        self._lin_cov = self._diag(
            self.get_parameter('linear_acceleration_covariance').get_parameter_value().double_array_value)

        # Telemetry is published BEST_EFFORT depth-1 by the micro-ROS bridge; match it.
        sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        # Out RELIABLE: robot_localization subscribes RELIABLE, which never matches
        # a BEST_EFFORT publisher (the EKF silently got no gyro); a reliable
        # publisher also serves best-effort subscribers.
        self.pub = self.create_publisher(
            Imu, imu_topic,
            QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                       history=HistoryPolicy.KEEP_LAST, depth=10))
        self.create_subscription(BackState, backstate_topic, self._on_backstate, sensor_qos)

        self._yaw_rate_scale = float(self.get_parameter('yaw_rate_scale').value)

        self._invalid_since = None     # monotonic time the data went all-zero
        self._next_warn = 0.0
        self.get_logger().info(
            f'imu_bridge up: "{backstate_topic}".imu -> "{imu_topic}" (frame_id={self.frame_id}, '
            f'yaw rate x {self._yaw_rate_scale})')

    @staticmethod
    def _diag(vals):
        """Expand a length-3 diagonal into a row-major 3x3 covariance matrix."""
        v = list(vals) if vals is not None else []
        if len(v) != 3:
            v = [0.0, 0.0, 0.0]
        return [
            v[0], 0.0, 0.0,
            0.0, v[1], 0.0,
            0.0, 0.0, v[2],
        ]

    def _on_backstate(self, msg: BackState):
        g = msg.imu
        now = time.monotonic()
        if not imu_valid(g):
            if self._invalid_since is None:
                self._invalid_since = now
            if now >= self._next_warn:
                self._next_warn = now + 30.0
                self.get_logger().warn(
                    'No BNO085 data from the back board (IMU block all-zero) for '
                    f'{now - self._invalid_since:.0f} s: not publishing "imu". '
                    'Tilt e-stop and gyro fusion are off until it returns.')
            return
        if self._invalid_since is not None:
            self.get_logger().info(
                f'BNO085 data is back after {now - self._invalid_since:.1f} s')
            self._invalid_since = None
            self._next_warn = 0.0

        imu = Imu()
        imu.header.stamp = self.get_clock().now().to_msg()
        imu.header.frame_id = self.frame_id

        imu.orientation.x = g.orientation_x
        imu.orientation.y = g.orientation_y
        imu.orientation.z = g.orientation_z
        imu.orientation.w = g.orientation_w

        imu.angular_velocity.x = g.angular_velocity_x
        imu.angular_velocity.y = g.angular_velocity_y
        imu.angular_velocity.z = g.angular_velocity_z * self._yaw_rate_scale

        imu.linear_acceleration.x = g.linear_acceleration_x
        imu.linear_acceleration.y = g.linear_acceleration_y
        imu.linear_acceleration.z = g.linear_acceleration_z

        imu.orientation_covariance = list(self._orient_cov)
        imu.angular_velocity_covariance = list(self._ang_cov)
        imu.linear_acceleration_covariance = list(self._lin_cov)

        # When the firmware has decoupled the compass (nearby motor current
        # corrupting the magnetometer), the quaternion is the game rotation
        # vector with a free/relative yaw. Mark orientation unavailable to fusion
        # via the robot_localization convention (covariance[0] = -1.0) so any
        # absolute-yaw consumer drops it for this message instead of following
        # the RV->GRV swap. Angular velocity / acceleration stay valid.
        if not g.orientation_reliable:
            imu.orientation_covariance[0] = -1.0

        self.pub.publish(imu)


def main(args=None):
    rclpy.init(args=args)
    node = ImuBridge()
    try:
        spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
