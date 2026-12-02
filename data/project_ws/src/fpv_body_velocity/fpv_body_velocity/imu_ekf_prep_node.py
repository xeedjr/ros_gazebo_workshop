# Stamps the Madgwick IMU with a non-zero covariance for robot_localization.
#
# The Gazebo IMU bridge (gz.msgs.IMU carries no covariance) and the Madgwick
# filter can leave the covariance matrices at zero. robot_localization treats
# a zero-variance measurement as a perfect one, so the filter would snap to
# every raw reading and jitter (or go numerically unstable). This node
# republishes the IMU with conservative, hardware-realistic variances on
# /imu/data_ekf, which the EKF (config/ekf_fpv.yaml, imu0) fuses.
#
# Works identically in sim (Gazebo IMU -> Madgwick) and on the real drone
# (BNO080 -> Madgwick): the variances are chosen for real MEMS behaviour and
# are simply more conservative than the (cleaner) sim sensor.

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu


class ImuEkfPrepNode(Node):

    def __init__(self):
        super().__init__('imu_ekf_prep_node')

        self.declare_parameter('input_topic', '/imu/data')
        self.declare_parameter('output_topic', '/imu/data_ekf')
        # Variances (diagonal). Kept as parameters so the real-drone numbers
        # can be retuned without touching code.
        self.declare_parameter('orientation_variance', 0.01)          # ~5.7 deg / axis
        self.declare_parameter('angular_velocity_variance', 1.0e-4)   # 0.01 rad/s
        self.declare_parameter('linear_acceleration_variance', 1.0e-2)  # 0.1 m/s^2

        in_topic = self.get_parameter('input_topic').value
        out_topic = self.get_parameter('output_topic').value
        self._ov = self.get_parameter('orientation_variance').value
        self._av = self.get_parameter('angular_velocity_variance').value
        self._lv = self.get_parameter('linear_acceleration_variance').value

        self._pub = self.create_publisher(Imu, out_topic, 50)
        self.create_subscription(Imu, in_topic, self._callback, 50)
        self.get_logger().info(
            f'imu_ekf_prep_node: {in_topic} -> {out_topic} '
            f'(variances: ori={self._ov}, av={self._av}, la={self._lv})')

    def _callback(self, msg: Imu):
        out = Imu()
        out.header = msg.header
        out.orientation = msg.orientation
        out.angular_velocity = msg.angular_velocity
        out.linear_acceleration = msg.linear_acceleration
        out.orientation_covariance = [self._ov, 0.0, 0.0,
                                      0.0, self._ov, 0.0,
                                      0.0, 0.0, self._ov]
        out.angular_velocity_covariance = [self._av, 0.0, 0.0,
                                           0.0, self._av, 0.0,
                                           0.0, 0.0, self._av]
        out.linear_acceleration_covariance = [self._lv, 0.0, 0.0,
                                              0.0, self._lv, 0.0,
                                              0.0, 0.0, self._lv]
        self._pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    rclpy.spin(ImuEkfPrepNode())
    rclpy.shutdown()


if __name__ == '__main__':
    main()
