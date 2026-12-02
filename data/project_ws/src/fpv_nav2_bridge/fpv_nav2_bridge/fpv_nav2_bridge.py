import rclpy
from rclpy.node import Node
from rclpy.time import Time
from geometry_msgs.msg import Twist
from std_msgs.msg import UInt16MultiArray


def _clamp(n, lo, hi):
    return max(lo, min(hi, n))


class FpvNav2Bridge(Node):
    """Convert Nav2's 2D velocity command into the FPV RC control channel.

    Subscribes to a geometry_msgs/Twist (Nav2's /cmd_vel, remapped to
    /cmd_vel_nav) and publishes a std_msgs/UInt16MultiArray on
    /rc_input_corrected -- the same channel fpv_controll already consumes.

    Channel layout (matches fpv_controll.rc_input_callback):
        data[0] = roll    (1500 centre, +/-500 -> +/-20 deg)
        data[1] = pitch   (1500 centre, +/-500 -> +/-20 deg)
        data[2] = yaw     (1500 centre, +/-500 -> +/-50 deg/s, sign flipped)
        data[3] = throttle(1500 = hover / altitude-hold)

    The pitch/roll/yaw signs and scales are parameters because the exact
    forward/left/yaw conventions depend on the drone orientation and must be
    verified in the simulation. Throttle is held at hover so the altitude PID
    in fpv_controll keeps the drone level while it moves on the map.
    """

    def __init__(self):
        super().__init__('fpv_nav2_bridge')

        self.cmd_vel_topic = self.declare_parameter('cmd_vel_topic', '/cmd_vel_nav').value
        self.output_topic = self.declare_parameter('output_topic', '/rc_input_corrected').value
        self.throttle = float(self.declare_parameter('throttle', 1500.0).value)

        self.pitch_scale = float(self.declare_parameter('pitch_scale', 8.0).value)   # deg of pitch per m/s of x
        self.roll_scale = float(self.declare_parameter('roll_scale', 8.0).value)     # deg of roll  per m/s of y
        self.yaw_scale = float(self.declare_parameter('yaw_scale', 30.0).value)      # deg/s yaw per rad/s of z
        self.pitch_sign = float(self.declare_parameter('pitch_sign', 1.0).value)
        self.roll_sign = float(self.declare_parameter('roll_sign', -1.0).value)
        self.yaw_sign = float(self.declare_parameter('yaw_sign', 1.0).value)

        self.max_pitch_deg = float(self.declare_parameter('max_pitch_deg', 18.0).value)
        self.max_roll_deg = float(self.declare_parameter('max_roll_deg', 18.0).value)
        self.max_yaw_rate = float(self.declare_parameter('max_yaw_rate', 40.0).value)
        self.idle_timeout = float(self.declare_parameter('idle_timeout', 0.5).value)

        self._latest = None
        self._latest_stamp = Time()

        self.subscription = self.create_subscription(
            Twist, self.cmd_vel_topic, self._cmd_vel_cb, 10)
        self.publisher = self.create_publisher(
            UInt16MultiArray, self.output_topic, 10)

        self.timer = self.create_timer(0.02, self._publish)  # 50 Hz
        self.get_logger().info(
            'fpv_nav2_bridge: %s -> %s (throttle=%s hover)'
            % (self.cmd_vel_topic, self.output_topic, self.throttle))

    def _cmd_vel_cb(self, msg):
        self._latest = msg
        self._latest_stamp = self.get_clock().now()

    def _hover(self):
        return UInt16MultiArray(
            data=[int(1500), int(1500), int(1500), int(self.throttle)])

    def _publish(self):
        twist = self._latest
        stale = (self.get_clock().now() - self._latest_stamp).nanoseconds * 1e-9
        if twist is None or stale > self.idle_timeout:
            self.publisher.publish(self._hover())
            return

        x, y, z = twist.linear.x, twist.linear.y, twist.angular.z

        pitch_deg = _clamp(self.pitch_sign * x * self.pitch_scale,
                           -self.max_pitch_deg, self.max_pitch_deg)
        roll_deg = _clamp(self.roll_sign * y * self.roll_scale,
                          -self.max_roll_deg, self.max_roll_deg)
        yaw_rate = _clamp(self.yaw_sign * z * self.yaw_scale,
                          -self.max_yaw_rate, self.max_yaw_rate)

        # fpv_controll: angle deg = (channel-1500)/500*20  -> channel = 1500 + deg*25
        #               yaw deg/s = (channel-1500)/500*50*-1 -> channel = 1500 - rate*10
        in_roll = _clamp(1500 + roll_deg * 25.0, 1000, 2000)
        in_pitch = _clamp(1500 + pitch_deg * 25.0, 1000, 2000)
        in_yaw = _clamp(1500 - yaw_rate * 10.0, 1000, 2000)
        in_thr = _clamp(self.throttle, 1000, 2000)

        msg = UInt16MultiArray(
            data=[int(in_roll), int(in_pitch), int(in_yaw), int(in_thr)])
        self.publisher.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = FpvNav2Bridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
