# FPV velocity + position hold controller.
#
# Sits between the RC input (/rc_input) and the 250 Hz attitude controller
# (fpv_controll/controll.py), and is the single manual-mode publisher of the
# only control output on /rc_input_corrected:
#
#     /rc_input (UInt16MultiArray [roll,pitch,yaw,thr,btnA,swB,swC,btnD,swE])
#     /fpv/cmd_vel (geometry_msgs/Twist, optional)
#            |
#            v
#     velocity_control_node  ---->  /rc_input_corrected  ---->  fpv_controll
#            |                                   (UInt16MultiArray [roll,pitch,yaw,thr])
#     /fpv/body_velocity, /odometry/filtered, /imu/data  (feedback)
#
# Two modes, selected by TX12 switchB (/rc_input data[5], debounced 200 ms):
#   MANUAL (switchB off): pass-through of [roll,pitch,yaw,thr] from /rc_input.
#       Identical feel to the pre-change stack.
#   HOLD   (switchB on, and hold-ready): relative velocity + position hold.
#       Sticks and/or a Twist on /fpv/cmd_vel set a target velocity in the
#       gravity-level plane tied to the drone's yaw; an immediate attitude
#       component (manual feel) plus a velocity-PI correction (position hold)
#       drive the measured body-frame velocity to that target. Centred = hold.
#
# Stabilisation feedback is the EKF horizontal-plane velocity in the body
# frame: robot_localization EKF (/odometry/filtered) ->
# fpv_body_velocity/body_velocity_node -> /fpv/body_velocity
# (body frame: x=forward, y=left (right = -y), z=up). The altimeter-anchored
# EKF z (/odometry/filtered pose z) is the vertical-position authority. The
# gravity-referenced Madgwick attitude (/imu/data) defines the command plane
# so forward/right commands carry no vertical component from body tilt.
#
# Safety:
#   * /rc_input stale > stale_timeout -> level hover [1500 x 4] in ANY mode.
#   * In HOLD, if the observations go stale -> HOLD_STALE: manual pass-through
#     (the drone stays level); re-arms automatically when fresh again.
#
# The node is pure ROS (no Gazebo dependency) so the same topic chain works on
# the real drone (BNO080 + stereo + baro). It is crash-proof: it does nothing
# until the first /rc_input arrives and never raises on partial data.

import math

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import Twist, TwistStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from std_msgs.msg import Float64MultiArray, String, UInt16MultiArray

# RC channel centre and half-range (1500 centre, +/-500).
CENTER = 1500
RANGE = 500
# Channel -> control (inverted from fpv_controll/controll.py):
#   angle deg  = (ch-1500)/500*20    -> ch = 1500 + deg*25
#   yaw deg/s  = (ch-1500)/500*50*-1 -> ch = 1500 - rate*10
#   vert m/s   = (ch-1500)/500*2.5   -> ch = 1500 + v*200


def _clamp(n, lo, hi):
    return max(lo, min(hi, n))


def quat_to_rot_matrix(x, y, z, w):
    """R such that v_world = R * v_body (body -> world), same as
    fpv_body_velocity.body_velocity_node.quat_to_rot_matrix."""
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


def rot_transpose_vec(r, v):
    """v_body = R^T * v_world (same index pattern as
    fpv_body_velocity.body_velocity_node.rotate_to_body)."""
    return [
        r[0][0] * v[0] + r[1][0] * v[1] + r[2][0] * v[2],
        r[0][1] * v[0] + r[1][1] * v[1] + r[2][1] * v[2],
        r[0][2] * v[0] + r[1][2] * v[1] + r[2][2] * v[2],
    ]


def yaw_from_quat(x, y, z, w):
    siny = 2.0 * (w * z + x * y)
    cosy = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny, cosy)


class VelocityControlNode(Node):

    def __init__(self):
        super().__init__('velocity_control_node')

        # Gains are live-tunable with `ros2 param set /velocity_control_node
        # <name> <value>` (re-read every cycle) -- tune per world/airframe.
        #
        # Horizontal velocity law notes (validated in sim):
        #   * ki_v is 0.0 by design: the relative hold needs a clean, windup-free
        #     law so that centred = hold and a removed command decelerates
        #     promptly. A proportional-only law has zero steady-state error at a
        #     zero-velocity (hold) setpoint, which is the primary use case.
        #   * kp_v / corr_max_deg give the attitude authority used to chase the
        #     velocity error. Raise corr_max_deg if the airframe needs more
        #     pitch to reach a commanded speed; the sparse sim world (Depot)
        #     limits sustained speed to ~0.5 m/s, so 1.0 m/s commands saturate.
        specs = {
            'vmax_horizontal': 2.0,        # m/s  (stick full deflection)
            'vmax_vertical': 2.5,          # m/s  (stick full deflection / alt-hold limit)
            'yaw_rate_max_deg': 50.0,      # deg/s (topic yaw clamp)
            'max_angle_deg': 20.0,         # deg   (attitude command limit)
            'stick_gain': 1.0,             # 1.0 = manual feel; 0.0 = pure velocity
            'kp_v': 8.0,                   # deg per m/s (velocity law proportional)
            'ki_v': 0.0,                   # deg per (m/s*s) (0.0 = P-only, no windup)
            'corr_max_deg': 15.0,          # deg   (velocity correction limit)
            'alt_kp': 0.8,                 # m/s per m (alt-hold proportional)
            'alt_ki': 0.1,                 # m/s per (m*s) (alt-hold integral)
            'slew_rate_deg_s': 40.0,       # deg/s (attitude command slew limit)
            'lpf_cutoff_hz': 4.0,          # Hz    (measured-velocity low-pass)
            'min_proj': 0.5,               # nose-near-vertical fallback threshold
            'deadband': 0.05,              # stick deadband (norm units, 0..1)
            'loop_hz': 20.0,               # control loop rate
            'stale_timeout': 0.5,          # s
            'switch_debounce': 0.2,        # s
            'pitch_sign': 1.0,             # verification-only sign params
            'roll_sign': 1.0,
            'yaw_sign': 1.0,
        }
        self.p = {}
        self._param_names = list(specs.keys())
        for name, default in specs.items():
            self.declare_parameter(name, default)
            self.p[name] = float(self.get_parameter(name).value)

        # ---- publishers ----
        self.pub_rc = self.create_publisher(UInt16MultiArray, '/rc_input_corrected', 10)
        self.pub_status = self.create_publisher(String, '/fpv/flight_status', 10)
        self.pub_px = self.create_publisher(Float64MultiArray, '/fpv/vel_pid/x', 10)
        self.pub_py = self.create_publisher(Float64MultiArray, '/fpv/vel_pid/y', 10)
        self.pub_pz = self.create_publisher(Float64MultiArray, '/fpv/vel_pid/z', 10)

        # ---- subscribers ----
        self.create_subscription(UInt16MultiArray, '/rc_input', self._rc_cb, 10)
        self.create_subscription(TwistStamped, '/fpv/body_velocity', self._bv_cb, 10)
        self.create_subscription(Odometry, '/odometry/filtered', self._odom_cb, 10)
        self.create_subscription(Imu, '/imu/data', self._imu_cb, 10)
        self.create_subscription(Twist, '/fpv/cmd_vel', self._cmd_cb, 10)

        # ---- latched inputs + receipt timestamps ----
        self._rc = None          # list of RC channels
        self._rc_t = None
        self._bv = None          # (vx, vy, vz) body frame
        self._bv_t = None
        self._z = None           # EKF altitude (m)
        self._odom_t = None
        self._quat = None        # (x, y, z, w) Madgwick orientation
        self._imu_t = None
        self._cmd = None         # geometry_msgs/Twist
        self._cmd_t = None

        # ---- mode / debounce state ----
        self._switch_state = False          # debounced: True = hold
        self._switch_cand = None
        self._switch_cand_t = None
        self._hold_ready = False
        self._hold_ready_since = None
        self._in_hold = False               # produced HOLD output last tick

        # ---- integrals + slew state (reset on HOLD entry) ----
        self._integ_x = 0.0
        self._integ_y = 0.0
        self._integ_alt = 0.0
        self._angle_pitch = 0.0
        self._angle_roll = 0.0

        # ---- measured-velocity low-pass ----
        self._lv = [0.0, 0.0, 0.0]
        self._lv_init = False

        self._now = self.get_clock().now()
        self._last_t = None
        self._log_holdnr_t = None

        self.timer = self.create_timer(1.0 / self.p['loop_hz'], self._tick)
        self.get_logger().info(
            'velocity_control_node: /rc_input + /fpv/cmd_vel + /fpv/body_velocity '
            '+ /odometry/filtered + /imu/data -> /rc_input_corrected '
            '(MANUAL pass-through / HOLD velocity+position)')

    # ------------------------------------------------------------------ #
    # callbacks                                                          #
    # ------------------------------------------------------------------ #
    def _rc_cb(self, msg):
        if len(msg.data) >= 6:
            self._rc = list(msg.data)
            self._rc_t = self.get_clock().now()

    def _bv_cb(self, msg):
        self._bv = (msg.twist.linear.x, msg.twist.linear.y, msg.twist.linear.z)
        self._bv_t = self.get_clock().now()

    def _odom_cb(self, msg):
        self._z = float(msg.pose.pose.position.z)
        self._odom_t = self.get_clock().now()

    def _imu_cb(self, msg):
        o = msg.orientation
        self._quat = (o.x, o.y, o.z, o.w)
        self._imu_t = self.get_clock().now()

    def _cmd_cb(self, msg):
        self._cmd = msg
        self._cmd_t = self.get_clock().now()

    # ------------------------------------------------------------------ #
    # helpers                                                            #
    # ------------------------------------------------------------------ #
    def _fresh(self, t):
        return (t is not None and
                (self._now - t).nanoseconds * 1e-9 < self.p['stale_timeout'])

    def _slew(self, prev, target, dt, rate):
        step = rate * dt
        d = target - prev
        if d > step:
            return prev + step
        if d < -step:
            return prev - step
        return target

    def _project(self, v_fwd, v_right, v_up):
        """Build the body-frame velocity command from pilot-frame magnitudes
        (forward, right, up) by projecting the command onto the horizontal
        plane perpendicular to gravity, then rotating back to the body frame.
        This guarantees forward/right commands carry no vertical component
        from body tilt (the user's gravity-level command-plane requirement)."""
        p = self.p
        qx, qy, qz, qw = self._quat
        r = quat_to_rot_matrix(qx, qy, qz, qw)
        # f = nose direction in E = first column of r (body x in E).
        fx, fy = r[0][0], r[1][0]
        n = math.sqrt(fx * fx + fy * fy)
        if n < p['min_proj']:
            psi = yaw_from_quat(qx, qy, qz, qw)
            fxh, fyh = math.cos(psi), math.sin(psi)
        else:
            fxh, fyh = fx / n, fy / n
        # r_h = f_h x up (up=[0,0,1]) -> (fyh, -fxh, 0) = right, horizontal.
        rx, ry = fyh, -fxh
        v_e = [v_fwd * fxh + v_right * rx,
               v_fwd * fyh + v_right * ry,
               v_up]
        return rot_transpose_vec(r, v_e)

    def _alt_hold(self, dt):
        """Altitude PI: drive EKF z to the latched reference (relative hold)."""
        p = self.p
        err = self._alt_ref - self._z
        bound = p['vmax_vertical'] / p['alt_ki'] if p['alt_ki'] > 0.0 else 1.0e6
        self._integ_alt = _clamp(self._integ_alt + err * dt, -bound, bound)
        vz = p['alt_kp'] * err + p['alt_ki'] * self._integ_alt
        return _clamp(vz, -p['vmax_vertical'], p['vmax_vertical'])

    def _passthrough_rc(self):
        rc = self._rc
        return UInt16MultiArray(
            data=[int(rc[0]), int(rc[1]), int(rc[2]), int(rc[3])])

    def _publish(self, rc_msg, status):
        self.pub_rc.publish(rc_msg)
        s = String()
        s.data = status
        self.pub_status.publish(s)

    def _on_hold_entry(self):
        self._alt_ref = self._z if self._z is not None else 0.0
        self._integ_x = 0.0
        self._integ_y = 0.0
        self._integ_alt = 0.0
        self._angle_pitch = 0.0
        self._angle_roll = 0.0
        if self._bv is not None:
            self._lv = list(self._bv)
            self._lv_init = True
        self.get_logger().info(
            'velocity_control_node: HOLD armed, alt_ref=%.3f m' % self._alt_ref)

    def _log_hold_not_ready(self, now):
        if self._log_holdnr_t is None or \
                (now - self._log_holdnr_t).nanoseconds * 1e-9 >= 1.0:
            self.get_logger().info(
                'velocity_control_node: HOLD requested but not ready '
                '(/fpv/body_velocity, /odometry/filtered, /imu/data must all be '
                'fresh <%.2f s for >=2 s); staying MANUAL' % self.p['stale_timeout'])
            self._log_holdnr_t = now

    # ------------------------------------------------------------------ #
    # control loop (20 Hz)                                               #
    # ------------------------------------------------------------------ #
    def _tick(self):
        self._now = self.get_clock().now()
        now = self._now

        # Re-read tunable parameters each cycle so the gains can be tuned live
        # with `ros2 param set /velocity_control_node <name> <value>` without
        # restarting the node (the plan tunes per validation in sim).
        for _n in self._param_names:
            self.p[_n] = float(self.get_parameter(_n).value)

        # dt for the integrators (clamped; nominal on the first tick).
        if self._last_t is None:
            dt = 1.0 / self.p['loop_hz']
        else:
            dt = (now - self._last_t).nanoseconds * 1e-9
            if dt <= 0.0:
                dt = 1.0 / self.p['loop_hz']
            dt = _clamp(dt, 0.001, 0.5)
        self._last_t = now

        # Keep the measured-velocity low-pass warm at all times.
        if self._bv is not None:
            tau = 1.0 / (2.0 * math.pi * self.p['lpf_cutoff_hz'])
            a = dt / (tau + dt)
            if not self._lv_init:
                self._lv = list(self._bv)
                self._lv_init = True
            else:
                for i in range(3):
                    self._lv[i] += a * (self._bv[i] - self._lv[i])

        # Debounce the TX12 switchB.
        if self._rc is not None:
            raw_hold = self._rc[5] > CENTER
            if raw_hold != self._switch_state:
                if self._switch_cand != raw_hold:
                    self._switch_cand = raw_hold
                    self._switch_cand_t = now
                elif (now - self._switch_cand_t).nanoseconds * 1e-9 \
                        >= self.p['switch_debounce']:
                    self._switch_state = raw_hold
                    self._switch_cand = None
                    self._switch_cand_t = None
            else:
                self._switch_cand = None
                self._switch_cand_t = None

        # Hold-ready: the three observation topics fresh for >= 2 s.
        obs_fresh = (self._fresh(self._bv_t) and self._fresh(self._odom_t)
                     and self._fresh(self._imu_t))
        if obs_fresh:
            if self._hold_ready_since is None:
                self._hold_ready_since = now
            if (now - self._hold_ready_since).nanoseconds * 1e-9 >= 2.0:
                self._hold_ready = True
        else:
            self._hold_ready_since = None
            self._hold_ready = False

        # Lazy init: do not command the drone before the first RC message.
        if self._rc is None:
            return

        was_in_hold = self._in_hold
        self._in_hold = False

        # RC loss -> level hover in any mode.
        if not self._fresh(self._rc_t):
            self._publish(UInt16MultiArray(
                data=[CENTER, CENTER, CENTER, CENTER]), 'MANUAL')
            return

        want_hold = self._switch_state and self._hold_ready
        # All feedback available + fresh for a stable HOLD output.
        hold_ok = (obs_fresh and self._quat is not None and self._z is not None
                   and self._bv is not None)

        if want_hold and hold_ok:
            if not was_in_hold:
                self._on_hold_entry()
            self._in_hold = True
            self._publish_hold(dt)
        elif want_hold:
            # In hold intent but a feedback source went stale.
            if was_in_hold:
                self.get_logger().warn(
                    'velocity_control_node: feedback stale in HOLD -> HOLD_STALE '
                    '(manual pass-through); re-arming when fresh again')
            self._publish(self._passthrough_rc(), 'HOLD_STALE')
        else:
            if self._switch_state and not self._hold_ready:
                self._log_hold_not_ready(now)
            self._publish(self._passthrough_rc(), 'MANUAL')

    def _publish_hold(self, dt):
        p = self.p
        rc = self._rc
        lv = self._lv

        # ---- command source: topic wins when fresh, else sticks ----
        topic_active = self._fresh(self._cmd_t) and self._cmd is not None
        if topic_active:
            c = self._cmd
            v_fwd = c.linear.x
            v_right = c.linear.y
            v_up = c.linear.z
            yaw_rate_deg = _clamp(c.angular.z * (180.0 / math.pi),
                                  -p['yaw_rate_max_deg'], p['yaw_rate_max_deg'])
            v_up_hold = abs(c.linear.z) <= p['deadband']   # z = 0 -> alt-hold
            stick_pitch = 0.0
            stick_roll = 0.0
        else:
            norm_pitch = _clamp((rc[1] - CENTER) / RANGE, -1.0, 1.0)
            norm_roll = _clamp((rc[0] - CENTER) / RANGE, -1.0, 1.0)
            norm_thr = _clamp((rc[3] - CENTER) / RANGE, -1.0, 1.0)
            v_fwd = norm_pitch * p['vmax_horizontal'] if abs(norm_pitch) > p['deadband'] else 0.0
            v_right = norm_roll * p['vmax_horizontal'] if abs(norm_roll) > p['deadband'] else 0.0
            v_up = (norm_thr if abs(norm_thr) > p['deadband'] else 0.0) * p['vmax_vertical']
            v_up_hold = abs(norm_thr) <= p['deadband']
            yaw_rate_deg = None                              # stick yaw pass-through
            # Immediate manual-feel attitude (exact manual transform: norm*20 deg).
            stick_pitch = p['stick_gain'] * (norm_pitch if abs(norm_pitch) > p['deadband'] else 0.0) * 20.0
            stick_roll = p['stick_gain'] * (norm_roll if abs(norm_roll) > p['deadband'] else 0.0) * 20.0

        # ---- body-frame command (gravity-level projection) ----
        v_cmd_body = self._project(v_fwd, v_right, v_up)

        # ---- horizontal velocity PI (feedback = EKF body-frame velocity) ----
        # x = forward -> pitch channel, y = left -> roll channel.
        err_x = v_cmd_body[0] - lv[0]
        err_y = v_cmd_body[1] - lv[1]
        v_bound = p['corr_max_deg'] / p['ki_v'] if p['ki_v'] > 0.0 else 1.0e6
        self._integ_x = _clamp(self._integ_x + err_x * dt, -v_bound, v_bound)
        self._integ_y = _clamp(self._integ_y + err_y * dt, -v_bound, v_bound)
        corr_x = _clamp(p['kp_v'] * err_x + p['ki_v'] * self._integ_x,
                        -p['corr_max_deg'], p['corr_max_deg'])
        corr_y = _clamp(p['kp_v'] * err_y + p['ki_v'] * self._integ_y,
                        -p['corr_max_deg'], p['corr_max_deg'])

        angle_pitch = _clamp(stick_pitch + corr_x, -p['max_angle_deg'], p['max_angle_deg'])
        angle_roll = _clamp(stick_roll + corr_y, -p['max_angle_deg'], p['max_angle_deg'])
        angle_pitch = self._slew(self._angle_pitch, angle_pitch, dt, p['slew_rate_deg_s'])
        angle_roll = self._slew(self._angle_roll, angle_roll, dt, p['slew_rate_deg_s'])
        self._angle_pitch = angle_pitch
        self._angle_roll = angle_roll

        ch_pitch = int(_clamp(CENTER + p['pitch_sign'] * angle_pitch * 25.0,
                              CENTER - RANGE, CENTER + RANGE))
        ch_roll = int(_clamp(CENTER + p['roll_sign'] * angle_roll * 25.0,
                             CENTER - RANGE, CENTER + RANGE))

        # ---- vertical: alt-hold when centred, else vertical velocity ----
        if v_up_hold:
            vz_cmd = self._alt_hold(dt)
        else:
            vz_cmd = _clamp(v_up, -p['vmax_vertical'], p['vmax_vertical'])
        ch_thr = int(_clamp(CENTER + vz_cmd * 200.0, CENTER - RANGE, CENTER + RANGE))

        # ---- yaw: stick pass-through (deadband -> 1500) or topic ----
        if topic_active:
            ch_yaw = int(_clamp(CENTER - p['yaw_sign'] * yaw_rate_deg * 10.0,
                                CENTER - RANGE, CENTER + RANGE))
        else:
            norm_yaw = (rc[2] - CENTER) / RANGE
            ch_yaw = CENTER if abs(norm_yaw) < p['deadband'] else int(_clamp(rc[2], CENTER - RANGE, CENTER + RANGE))

        self._publish(UInt16MultiArray(
            data=[ch_roll, ch_pitch, ch_yaw, ch_thr]), 'HOLD')

        # ---- debug traces [setpoint, measured, output] ----
        self.pub_px.publish(Float64MultiArray(
            data=[v_cmd_body[0], lv[0], angle_pitch]))
        self.pub_py.publish(Float64MultiArray(
            data=[v_cmd_body[1], lv[1], angle_roll]))
        self.pub_pz.publish(Float64MultiArray(
            data=[vz_cmd, lv[2], ch_thr]))


def main(args=None):
    rclpy.init(args=args)
    node = VelocityControlNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
