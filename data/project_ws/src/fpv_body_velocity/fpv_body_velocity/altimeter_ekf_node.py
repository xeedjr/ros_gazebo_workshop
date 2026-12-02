# Converts the altimeter into a nav_msgs/Odometry the robot_localization EKF
# can fuse as the vertical (z) reference.
#
#   /altimeter (ros_gz_interfaces/Altimeter):
#     vertical_position  (relative to the sensor reference at start, z up)
#     vertical_velocity  (z up)
#   -> /altimeter_odom (nav_msgs/Odometry, frame_id odom, child base_link):
#     twist.linear.z  = vertical_velocity        (from the first message)
#     pose.position.z = vertical_position - OFFSET (after the offset latch)
#
# Offset latch: the EKF's z lives in the VO odom frame (origin at VO init),
# while the altimeter is referenced to its start. On the first
# /odometry/filtered message the node latches OFFSET = alt_z - ekf_z, so
# published z positions are expressed in the EKF frame. Until then the pose z
# is published with a huge covariance (effectively unmeasured) so the EKF
# ignores it.
#
# In the EKF config (ekf_fpv.yaml) the altimeter is the ONLY vertical
# position source: the VO's z position drifts (verified: -1.45 m over
# ~25 min while static), so the VO keeps providing rates but not z position.
#
# In sim: Gazebo altimeter sensor (2 cm / 1 cm/s noise). On the real drone:
# a barometer driver publishing the same /altimeter topic; if absent the
# node stays idle and the EKF degrades to IMU + VO rates.

import math
import threading
from collections import deque

from nav_msgs.msg import Odometry
from rclpy.node import Node
from ros_gz_interfaces.msg import Altimeter


class AltimeterEkfNode(Node):

    UNMEASURED_VARIANCE = 1.0e4

    def __init__(self):
        super().__init__('altimeter_ekf_node')

        self.declare_parameter('input_topic', '/altimeter')
        self.declare_parameter('ekf_topic', '/odometry/filtered')
        self.declare_parameter('output_topic', '/altimeter_odom')
        # Diagonal variances. Defaults are the sim Gazebo altimeter noise
        # (2 cm position, 1 cm/s velocity); tune up for a real barometer
        # (e.g. 0.01 / 0.04).
        self.declare_parameter('position_variance', 0.0004)
        self.declare_parameter('velocity_variance', 0.0004)

        in_topic = self.get_parameter('input_topic').value
        ekf_topic = self.get_parameter('ekf_topic').value
        out_topic = self.get_parameter('output_topic').value
        self._pv = self.get_parameter('position_variance').value
        self._vv = self.get_parameter('velocity_variance').value

        self._offset = None
        self._lock = threading.Lock()
        # Recent altimeter samples (t, z) for stamp-aligned offset latching
        self._samples = deque(maxlen=100)

        self._pub = self.create_publisher(Odometry, out_topic, 10)
        self.create_subscription(Altimeter, in_topic, self._alt_cb, 10)
        self.create_subscription(Odometry, ekf_topic, self._ekf_cb, 10)
        self.get_logger().info(
            f'altimeter_ekf_node: {in_topic} + {ekf_topic} -> {out_topic} '
            f'(variances: pos={self._pv}, vel={self._vv})')

    def _alt_cb(self, msg: Altimeter):
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        with self._lock:
            self._samples.append((t, msg.vertical_position))
            offset = self._offset
            z = msg.vertical_position - offset if offset is not None else None

        out = Odometry()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = 'odom'
        out.child_frame_id = 'base_link'
        out.twist.twist.linear.z = msg.vertical_velocity
        out.twist.covariance = [0.0] * 9
        out.twist.covariance[8] = self._vv
        if z is None:
            out.pose.pose.position.z = 0.0
            out.pose.covariance = [0.0] * 36
            out.pose.covariance[8] = self.UNMEASURED_VARIANCE
        else:
            out.pose.pose.position.z = z
            out.pose.covariance = [0.0] * 36
            out.pose.covariance[8] = self._pv
        self._pub.publish(out)

    def _ekf_cb(self, msg: Odometry):
        if self._offset is not None:
            return
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        with self._lock:
            if not self._samples:
                return
            # Use the altimeter sample closest in time to the EKF message
            sample_t, sample_z = min(
                self._samples, key=lambda s: abs(s[0] - t))
            if abs(sample_t - t) > 0.5:
                return
            self._offset = sample_z - msg.pose.pose.position.z
        self.get_logger().info(
            f'altimeter_ekf_node: offset latched '
            f'(alt={sample_z:.3f} m, ekf_z={msg.pose.pose.position.z:.3f} m, '
            f'offset={self._offset:.3f} m)')


def main(args=None):
    import rclpy
    rclpy.init(args=args)
    rclpy.spin(AltimeterEkfNode())
    rclpy.shutdown()


if __name__ == '__main__':
    main()
