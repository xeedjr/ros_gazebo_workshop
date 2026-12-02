# Publishes the fused velocity in the body (base_link) frame - forward/right
# velocity in the air without GPS.
#
# Subscribes to the robot_localization EKF output (/odometry/filtered): the
# stereo-VO + IMU fusion, with pose and twist in the world (odom) frame and
# the fused attitude. The world-frame linear/angular velocity is rotated into
# the body frame with the fused attitude quaternion.
#
# Output: /fpv/body_velocity (geometry_msgs/TwistStamped, frame_id base_link)
#   linear.x = forward, linear.y = left (right = -linear.y), linear.z = up
#
# The same topic names exist in sim (Gazebo IMU/camera -> Madgwick ->
# RTAB-Map stereo_odometry -> EKF) and on the real drone (BNO080 + stereo
# camera -> same chain), so consumers work on both.

from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry

import rclpy
from rclpy.node import Node


def quat_to_rot_matrix(x, y, z, w):
    """Rotation matrix R such that v_world = R * v_body."""
    xx = x * x
    yy = y * y
    zz = z * z
    xy = x * y
    xz = x * z
    yz = y * z
    wx = w * x
    wy = w * y
    wz = w * z
    return [
        [1.0 - 2.0 * (yy + zz), 2.0 * (xy - wz), 2.0 * (xz + wy)],
        [2.0 * (xy + wz), 1.0 - 2.0 * (xx + zz), 2.0 * (yz - wx)],
        [2.0 * (xz - wy), 2.0 * (yz + wx), 1.0 - 2.0 * (xx + yy)],
    ]


def rotate_to_body(r, vx, vy, vz):
    """Rotate a world-frame vector into the body frame: v_body = R^T * v_world."""
    return [
        r[0][0] * vx + r[1][0] * vy + r[2][0] * vz,
        r[0][1] * vx + r[1][1] * vy + r[2][1] * vz,
        r[0][2] * vx + r[1][2] * vy + r[2][2] * vz,
    ]


class BodyVelocityNode(Node):

    def __init__(self):
        super().__init__('body_velocity_node')

        self.declare_parameter('ekf_topic', '/odometry/filtered')
        self.declare_parameter('output_topic', '/fpv/body_velocity')
        ekf_topic = self.get_parameter('ekf_topic').value
        output_topic = self.get_parameter('output_topic').value

        self._pub = self.create_publisher(TwistStamped, output_topic, 10)
        self.create_subscription(Odometry, ekf_topic, self._callback, 10)
        self.get_logger().info(
            f'body_velocity_node: {ekf_topic} -> {output_topic} '
            f'(base_link: x=forward, y=left/right=-y, z=up)')

    def _callback(self, msg: Odometry):
        o = msg.pose.pose.orientation
        r = quat_to_rot_matrix(o.x, o.y, o.z, o.w)

        lv = msg.twist.twist.linear
        la = msg.twist.twist.angular
        v_body = rotate_to_body(r, lv.x, lv.y, lv.z)
        a_body = rotate_to_body(r, la.x, la.y, la.z)

        out = TwistStamped()
        out.header = msg.header
        out.header.frame_id = 'base_link'
        out.twist.linear.x = v_body[0]
        out.twist.linear.y = v_body[1]
        out.twist.linear.z = v_body[2]
        out.twist.angular.x = a_body[0]
        out.twist.angular.y = a_body[1]
        out.twist.angular.z = a_body[2]
        self._pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    rclpy.spin(BodyVelocityNode())
    rclpy.shutdown()


if __name__ == '__main__':
    main()
