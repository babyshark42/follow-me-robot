#!/usr/bin/env python3
"""
sensor_covariance_node.py  -  covariances for the EKF inputs.

Gazebo's DiffDrive odometry and IMU arrive through the bridge with all-zero
covariances, which robot_localization reads as "perfect". This node copies
them with covariances that say how far each one can be trusted, so the EKF
weighs them sensibly (launch arg localization:=ekf):

  /odom -> /odom/wheel   vx: sigma 0.05 m/s, vy: sigma 0.01 m/s (no
                         sideways motion), wz: sigma 0.15 rad/s plus 0.3 x
                         |wz| (a turning differential drive slips, so its
                         wheel yaw rate is the least reliable reading)
  /imu  -> /imu/data     wz: sigma 0.01 rad/s (gyro, 2x the simulated noise
                         to cover the bias)

Lever arm: the driven wheels are 0.25 m ahead of base_link (axle_x), so
the cart turns about a point ahead of base_link and base_link itself moves
sideways at -axle_x * wz. The gz DiffDrive plugin (and diff_drive_controller)
report the axle's motion as base_link's, with vy = 0, which shifts the pose
by up to 2 x axle_x every half turn. /odom/wheel gets the correct vy, using
the gyro's wz (it does not slip). Only the twist of /odom is used by the
EKF, so the pose covariance is left large.
"""

from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu


def wheel_twist_covariance(wz, sd_vx=0.05, sd_vy=0.01, sd_wz=0.15, slip_gain=0.3):
    """6x6 row-major twist covariance for wheel odometry turning at wz [rad/s]."""
    cov = [0.0] * 36
    sd_turn = sd_wz + slip_gain * abs(wz)
    cov[0] = sd_vx ** 2
    cov[7] = sd_vy ** 2
    cov[14] = 1e6          # vz, roll and pitch rates: not measured (2D)
    cov[21] = 1e6
    cov[28] = 1e6
    cov[35] = sd_turn ** 2
    return cov


class SensorCovarianceNode(Node):

    def __init__(self):
        super().__init__('sensor_covariance_node')
        self.declare_parameter('gyro_sd', 0.01)        # rad/s
        self.declare_parameter('accel_sd', 0.1)        # m/s^2
        self.declare_parameter('wheel_vx_sd', 0.05)    # m/s
        self.declare_parameter('wheel_vy_sd', 0.01)    # m/s
        self.declare_parameter('wheel_wz_sd', 0.15)    # rad/s
        self.declare_parameter('wheel_slip_gain', 0.3)
        self.declare_parameter('axle_x', 0.25)         # driven axle ahead of base_link [m]
        self.gyro_wz = None
        self.odom_pub = self.create_publisher(Odometry, '/odom/wheel', 10)
        self.imu_pub = self.create_publisher(Imu, '/imu/data', qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odom', self._odom_cb, 10)
        self.create_subscription(Imu, '/imu', self._imu_cb, qos_profile_sensor_data)

    def _p(self, name):
        return self.get_parameter(name).value

    def _odom_cb(self, msg):
        wz = msg.twist.twist.angular.z if self.gyro_wz is None else self.gyro_wz
        msg.twist.twist.linear.y = -self._p('axle_x') * wz
        msg.twist.covariance = wheel_twist_covariance(
            msg.twist.twist.angular.z, self._p('wheel_vx_sd'), self._p('wheel_vy_sd'),
            self._p('wheel_wz_sd'), self._p('wheel_slip_gain'))
        msg.pose.covariance = [1e6 if i % 7 == 0 else 0.0 for i in range(36)]
        self.odom_pub.publish(msg)

    def _imu_cb(self, msg):
        self.gyro_wz = msg.angular_velocity.z
        g, a = self._p('gyro_sd') ** 2, self._p('accel_sd') ** 2
        msg.angular_velocity_covariance = [g, 0.0, 0.0, 0.0, g, 0.0, 0.0, 0.0, g]
        msg.linear_acceleration_covariance = [a, 0.0, 0.0, 0.0, a, 0.0, 0.0, 0.0, a]
        # Orientation is not used (no magnetometer on the real cart)
        msg.orientation_covariance = [-1.0] + [0.0] * 8
        self.imu_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = SensorCovarianceNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
