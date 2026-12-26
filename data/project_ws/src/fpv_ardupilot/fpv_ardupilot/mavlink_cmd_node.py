#!/usr/bin/env python3
"""MAVLink bridge node for the ArduPilot SITL FPV stack.

Connects to the SITL MAVLink stream (default ``tcp:127.0.0.1:5760`` - SITL's
serial0; SITL is started with ``--no-mavproxy`` so this node is the single
client) and exposes high-level commands plus a joystick RC override.

Services
    /mav/arm   (std_srvs/srv/SetBool)  data=true: arm, data=false: disarm
    /mav/land  (std_srvs/srv/Trigger)  NAV_LAND at the current position

Topics (subscriptions)
    /mav/mode     (std_msgs/msg/String)     flight mode name or number, e.g.
                                            "STABILIZE", "ALT_HOLD", "LOITER",
                                            "GUIDED", "AUTO", "RTL", "LAND"
                                            (LOITER is ArduPilot's position hold)
    /mav/takeoff  (std_msgs/msg/Float32)    takeoff altitude [m above home]
                                            (MAV_CMD_NAV_TAKEOFF, param7)
    /mav/move     (geometry_msgs/msg/Vector3) body-frame move (fwd, right, up)
                                            -> SET_POSITION_TARGET_GLOBAL_INT
    /cmd_vel_smoothed (geometry_msgs/msg/Twist)  Nav2 velocity bridge input
                                            (nav_vel_topic) -> SET_POSITION_TARGET_
                                            LOCAL_NED (BODY_NED velocity); see the
                                            nav_vel_* parameters below
    /joy          (sensor_msgs/msg/Joy)     joystick -> RC_CHANNELS_OVERRIDE

Topics (publishers)
    /mav/fix      (sensor_msgs/msg/NavSatFix)  latest GLOBAL_POSITION_INT
    /mav/rel_alt  (std_msgs/msg/Float32)       altitude AGL [m] (nav_goal_node)

Parameters
    mavlink_uri    (str)   default "tcp:127.0.0.1:5760"
    source_system   (int)  MAVLink system id of this GCS, default 255
    rc_enabled      (bool) send RC_CHANNELS_OVERRIDE from /joy, default true
    rc_rate_hz      (double) RC override send rate, default 30
    rc_timeout      (double) stop sending RC this long after the last /joy
                            message, default 0.5
    map_extra_axes  (bool) also map Joy axes 4..7 to RC channels 5..8,
                            default false (unknown axes could flip the flight
                            mode via ArduPilot's RC mode channels)
    roll_axis/pitch_axis/throttle_axis/yaw_axis (int) Joy axis indices,
                            mode-2 defaults 0/1/3/2
    nav_vel_enabled   (bool)   Nav2 velocity bridge on/off, default true
    nav_vel_topic     (str)    Twist topic consumed, default "/cmd_vel_smoothed"
    nav_vel_rate_hz   (double) setpoint send rate, default 10
    nav_vel_timeout   (double) max cmd_vel age forwarded as velocity, default 0.5
    nav_vel_hover_window (double) send zero-vel hover this long after cmd goes
                            stale, default 2.0 (then silent; ArduPilot GUID_TIMEOUT
                            ~3 s has already zeroed the velocity target)
    nav_vel_use_yaw_rate (bool) forward angular.z as yaw rate, default true
    nav_vel_yaw_sign  (double) yaw-rate sign (Nav2 CCW+ -> ArduPilot CW+), default -1

Notes
    - While /joy messages keep arriving, the four sticks are mapped to RC
      channels 1-4 (roll, pitch, throttle, yaw; PWM 1000..2000 around 1500)
      and sent at rc_rate_hz. When the stick goes idle the overrides stop and
      ArduPilot holds the last values - land/disarm before releasing the
      sticks, or set rc_enabled:=false.
    - The node sends a GCS heartbeat every second (prevents ArduPilot's GCS
      failsafe) and reconnects automatically if SITL restarts or the single
      TCP client slot is taken by another program (e.g. MAVProxy: stop this
      node or launch with mavlink_node:=false, then
      ``mavproxy.py --master=tcp:127.0.0.1:5760``).
"""

import math
import threading
import time

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import PoseStamped, Twist  # PoseStamped reserved (Phase 3); Twist = Nav2 velocity bridge
from geometry_msgs.msg import Vector3
from sensor_msgs.msg import Joy, NavSatFix
from std_msgs.msg import Float32, String
from std_srvs.srv import SetBool, Trigger

from pymavlink import mavutil

# ArduPilot Copter flight-mode numbers (MAVLink custom_mode). ArduPilot 4.x
# uses the Copter Mode::Number enum directly for custom_mode (verified against
# ArduCopter/mode.h + GCS_MAVLink_Copter.cpp heartbeat): LOITER=5, RTL=6,
# CIRCLE=7 -- NOT the legacy MAVLink custom-mode numbering (LOITER=6, RTL=7,
# CIRCLE=5) that older GCS integrations used.
FLIGHT_MODES = {
    'STABILIZE': 0,
    'ACRO': 1,
    'ALT_HOLD': 2,
    'AUTO': 3,
    'GUIDED': 4,
    'LOITER': 5,
    'RTL': 6,
    'CIRCLE': 7,
    'LAND': 9,
}

MAV_MODE_FLAG_CUSTOM_MODE_ENABLED = 1
MAV_MODE_FLAG_SAFETY_ARMED = 128

# SET_POSITION_TARGET type_mask: command latitude/longitude/altitude, ignore
# velocity/acceleration/yaw so ArduPilot flies to the target while holding the
# sent altitude and current heading (body-frame move -> global setpoint).
# NOTE: Z_IGNORE must NOT be set here. ArduCopter's handler lumps X|Y|Z into a
# single pos_ignore check (MAVLINK_SET_POS_TYPE_MASK_POS_IGNORE = X|Y|Z), so
# setting Z_IGNORE makes pos_ignore true and the handler falls into
# hold_position(), silently discarding the lat/lon target. Altitude is kept
# instead by sending the current relative altitude (see _move_cb).
_POS_ONLY_MASK = (
    mavutil.mavlink.POSITION_TARGET_TYPEMASK_VX_IGNORE
    | mavutil.mavlink.POSITION_TARGET_TYPEMASK_VY_IGNORE
    | mavutil.mavlink.POSITION_TARGET_TYPEMASK_VZ_IGNORE
    | mavutil.mavlink.POSITION_TARGET_TYPEMASK_AX_IGNORE
    | mavutil.mavlink.POSITION_TARGET_TYPEMASK_AY_IGNORE
    | mavutil.mavlink.POSITION_TARGET_TYPEMASK_AZ_IGNORE
    | mavutil.mavlink.POSITION_TARGET_TYPEMASK_YAW_IGNORE
    | mavutil.mavlink.POSITION_TARGET_TYPEMASK_YAW_RATE_IGNORE
)

# SET_POSITION_TARGET_LOCAL_NED type_mask for the Nav2 velocity bridge: command
# body-frame velocity (+ optional yaw rate), ignore position/acceleration and
# absolute yaw. With X|Y|Z set, ArduPilot's LOCAL_NED handler takes the
# `pos_ignore && !vel_ignore` branch -> set_vel_accel_NED_m(), i.e. the GUIDED
# velocity controller tracks the commanded velocity while its position loop
# holds altitude. YAW_RATE_IGNORE is left clear so the yaw rate is used; add it
# (see _send_nav_velocity) when yaw-rate forwarding is disabled.
_NAV_VEL_MASK = (
    mavutil.mavlink.POSITION_TARGET_TYPEMASK_X_IGNORE
    | mavutil.mavlink.POSITION_TARGET_TYPEMASK_Y_IGNORE
    | mavutil.mavlink.POSITION_TARGET_TYPEMASK_Z_IGNORE
    | mavutil.mavlink.POSITION_TARGET_TYPEMASK_AX_IGNORE
    | mavutil.mavlink.POSITION_TARGET_TYPEMASK_AY_IGNORE
    | mavutil.mavlink.POSITION_TARGET_TYPEMASK_AZ_IGNORE
    | mavutil.mavlink.POSITION_TARGET_TYPEMASK_YAW_IGNORE
)


class MavlinkCmdNode(Node):

    def __init__(self):
        super().__init__('mavlink_cmd_node')

        self.declare_parameter('mavlink_uri', 'tcp:127.0.0.1:5760')
        self.declare_parameter('source_system', 255)
        self.declare_parameter('rc_enabled', True)
        self.declare_parameter('rc_rate_hz', 30.0)
        self.declare_parameter('rc_timeout', 0.5)
        self.declare_parameter('map_extra_axes', False)
        self.declare_parameter('roll_axis', 0)
        self.declare_parameter('pitch_axis', 1)
        self.declare_parameter('throttle_axis', 3)
        self.declare_parameter('yaw_axis', 2)

        self._uri = self.get_parameter('mavlink_uri').value
        self._source_system = int(self.get_parameter('source_system').value)
        self._rc_enabled = bool(self.get_parameter('rc_enabled').value)
        self._rc_rate = float(self.get_parameter('rc_rate_hz').value)
        self._rc_timeout = float(self.get_parameter('rc_timeout').value)
        self._map_extra = bool(self.get_parameter('map_extra_axes').value)
        self._axes = {
            'roll': int(self.get_parameter('roll_axis').value),
            'pitch': int(self.get_parameter('pitch_axis').value),
            'throttle': int(self.get_parameter('throttle_axis').value),
            'yaw': int(self.get_parameter('yaw_axis').value),
        }

        self._master = None
        self._lock = threading.Lock()
        self._last_joy_time = 0.0
        self._joy_axes = None
        self._armed = False
        self._last_hb = 0.0
        self._yaw = 0.0
        self._lat = None
        self._lon = None
        self._alt = None
        self._rel_alt = None
        self._fix_pub = self.create_publisher(NavSatFix, '/mav/fix', 10)
        self._rel_alt_pub = self.create_publisher(Float32, '/mav/rel_alt', 10)

        self.create_subscription(Joy, '/joy', self._joy_cb, 10)
        self.create_subscription(String, '/mav/mode', self._mode_cb, 10)
        self.create_subscription(Float32, '/mav/takeoff', self._takeoff_cb, 10)
        self.create_subscription(Vector3, '/mav/move', self._move_cb, 10)
        self.create_service(SetBool, '/mav/arm', self._arm_srv)
        self.create_service(Trigger, '/mav/land', self._land_srv)

        # --- Nav2 velocity bridge (Phase 3) ----------------------------
        # Forwards Nav2's smoothed velocity command to ArduPilot as
        # SET_POSITION_TARGET_LOCAL_NED (BODY_NED, velocity-only) so the
        # GUIDED-mode velocity controller flies the planned path. Inert unless
        # something publishes nav_vel_topic (i.e. Nav2 is running), so it is
        # safe to leave enabled even when Nav2 is off.
        self.declare_parameter('nav_vel_enabled', True)
        self.declare_parameter('nav_vel_topic', '/cmd_vel_smoothed')
        self.declare_parameter('nav_vel_rate_hz', 10.0)
        self.declare_parameter('nav_vel_timeout', 0.5)
        self.declare_parameter('nav_vel_hover_window', 2.0)
        self.declare_parameter('nav_vel_use_yaw_rate', True)
        self.declare_parameter('nav_vel_yaw_sign', -1.0)
        self._nav_enabled = bool(self.get_parameter('nav_vel_enabled').value)
        self._nav_topic = str(self.get_parameter('nav_vel_topic').value)
        self._nav_rate = float(self.get_parameter('nav_vel_rate_hz').value)
        self._nav_timeout = float(self.get_parameter('nav_vel_timeout').value)
        self._nav_hover_window = float(self.get_parameter('nav_vel_hover_window').value)
        self._nav_use_yaw = bool(self.get_parameter('nav_vel_use_yaw_rate').value)
        self._nav_yaw_sign = float(self.get_parameter('nav_vel_yaw_sign').value)
        self._nav_cmd = None            # latest Twist (base_link) or None
        self._nav_cmd_time = 0.0        # monotonic time of last cmd
        self._nav_inhibit_until = 0.0   # manual /mav/move suppresses the bridge
        if self._nav_enabled and self._nav_topic:
            self.create_subscription(Twist, self._nav_topic, self._nav_cmd_cb, 10)
            self.create_timer(1.0 / max(self._nav_rate, 1.0), self._nav_vel_timer_cb)
            self.get_logger().info(
                'Nav2 velocity bridge: %s -> SET_POSITION_TARGET_LOCAL_NED '
                '(BODY_NED velocity) @ %.0f Hz' % (self._nav_topic, self._nav_rate))

        if self._rc_enabled and self._rc_rate > 0:
            self.create_timer(1.0 / self._rc_rate, self._rc_timer_cb)

        self._thread = threading.Thread(target=self._connect_loop, daemon=True)
        self._thread.start()

        self.get_logger().info(
            'mavlink_cmd_node up; will connect to %s (source_system=%d)'
            % (self._uri, self._source_system))

    # ------------------------------------------------------------------ link

    def _connect_loop(self):
        while rclpy.ok():
            try:
                self.get_logger().info('connecting to %s ...' % self._uri)
                master = mavutil.mavlink_connection(
                    self._uri, robust=True, source_system=self._source_system)
                with self._lock:
                    self._master = master
                self.get_logger().info('MAVLink connected to %s' % self._uri)
                self._request_streams(master)
                self._recv_loop(master)
            except Exception as e:
                self.get_logger().warn('MAVLink link error: %s' % e)
            finally:
                with self._lock:
                    self._master = None
            for _ in range(50):
                if not rclpy.ok():
                    return
                time.sleep(0.1)

    def _request_streams(self, master):
        try:
            master.mav.request_data_stream_send(1, 1, 0, 10, 1)
        except Exception as e:
            self.get_logger().warn('request data streams failed: %s' % e)

    def _recv_loop(self, master):
        while rclpy.ok():
            now = time.monotonic()
            if now - self._last_hb >= 1.0:
                master.mav.heartbeat_send(
                    mavutil.mavlink.MAV_TYPE_GCS,
                    mavutil.mavlink.MAV_AUTOPILOT_INVALID,
                    0, 0,
                    mavutil.mavlink.MAV_STATE_ACTIVE)
                self._last_hb = now
            msg = master.recv_match(blocking=True, timeout=1.0)
            if msg is None:
                continue
            self._handle_msg(msg)

    def _handle_msg(self, msg):
        t = msg.get_type()
        if t == 'HEARTBEAT':
            self._armed = bool(msg.base_mode & MAV_MODE_FLAG_SAFETY_ARMED)
            self.get_logger().info(
                'heartbeat: armed=%s mode=%s' % (self._armed, msg.custom_mode))
        elif t == 'GLOBAL_POSITION_INT':
            self._lat = msg.lat * 1e-7
            self._lon = msg.lon * 1e-7
            self._alt = msg.alt * 1e-3
            self._rel_alt = msg.relative_alt * 1e-3
            self._rel_alt_pub.publish(Float32(data=self._rel_alt))
            fix = NavSatFix()
            fix.header.stamp = self.get_clock().now().to_msg()
            fix.header.frame_id = 'map'
            fix.latitude = msg.lat * 1e-7
            fix.longitude = msg.lon * 1e-7
            fix.altitude = msg.alt * 1e-3
            fix.position_covariance_type = NavSatFix.COVARIANCE_TYPE_UNKNOWN
            # GLOBAL_POSITION_INT is only published with a valid fix; treat
            # receiving it as "position available".
            fix.status.status = 0 if (msg.lat != 0 or msg.lon != 0) else -1
            self._fix_pub.publish(fix)
        elif t == 'ATTITUDE':
            self._yaw = msg.yaw
        elif t == 'COMMAND_ACK':
            self.get_logger().info(
                'command ack: command=%d result=%d' % (msg.command, msg.result))

    # --------------------------------------------------------------- commands

    def _command_long(self, command, p1=0.0, p2=0.0, p3=0.0, p4=0.0,
                      p5=0.0, p6=0.0, p7=0.0):
        with self._lock:
            master = self._master
            if master is None:
                return False
            master.mav.command_long_send(
                1, 1, command, 0, p1, p2, p3, p4, p5, p6, p7)
        return True

    def _arm_srv(self, request, response):
        # param2 = 21196 is ArduPilot's "magic" force-arm value: it bypasses
        # the pre-arm checks. This is required here because the GCS RC override
        # holds the throttle at mid-stick (1500), which fails ArduPilot's
        # throttle-neutral arming check (RC_OPTIONS ARMING_CHECK_THROTTLE).
        # The value is ignored on disarm.
        ok = self._command_long(
            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
            p1=1.0 if request.data else 0.0,
            p2=21196.0 if request.data else 0.0)
        if ok:
            response.success = True
            response.message = 'arm/disarm command sent (data=%s)' % request.data
        else:
            response.success = False
            response.message = 'not connected to SITL'
        return response

    def _land_srv(self, request, response):
        ok = self._command_long(mavutil.mavlink.MAV_CMD_NAV_LAND)
        if ok:
            response.success = True
            response.message = 'land command sent'
        else:
            response.success = False
            response.message = 'not connected to SITL'
        return response

    def _mode_cb(self, msg):
        name = msg.data.strip().upper()
        if name in FLIGHT_MODES:
            mode = FLIGHT_MODES[name]
        else:
            try:
                mode = int(name)
            except ValueError:
                self.get_logger().warn(
                    'unknown flight mode "%s" (known: %s)'
                    % (msg.data, ', '.join(sorted(FLIGHT_MODES))))
                return
        with self._lock:
            master = self._master
            if master is None:
                self.get_logger().warn('set_mode: not connected')
                return
            master.mav.set_mode_send(
                1, MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, mode)
        self.get_logger().info('set mode -> %s (%d)' % (name, mode))

    def _takeoff_cb(self, msg):
        # MAV_CMD_NAV_TAKEOFF param7 = altitude [m] above home
        # (ArduPilot forces MAV_FRAME_GLOBAL_RELATIVE_ALT for this command).
        # NAV_TAKEOFF is only executed from GUIDED/AUTO -- in LOITER it is
        # accepted but ignored -- so switch to GUIDED first to guarantee the
        # takeoff actually runs.
        with self._lock:
            master = self._master
            if master is not None:
                master.mav.set_mode_send(
                    1, MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
                    FLIGHT_MODES['GUIDED'])
        ok = self._command_long(
            mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, p7=float(msg.data))
        if ok:
            self.get_logger().info(
                'takeoff to %.1f m above home (switched to GUIDED)' % msg.data)
        else:
            self.get_logger().warn('takeoff: not connected')

    def _move_cb(self, msg):
        # A manual move takes over from the Nav2 bridge for a few seconds so
        # the bridge's stale-hover setpoints don't fight the position move.
        self._nav_inhibit_until = time.monotonic() + 3.0
        f = float(msg.x)
        r = float(msg.y)
        u = float(msg.z)
        with self._lock:
            master = self._master
            if master is None:
                self.get_logger().warn('move: not connected')
                return
            lat = self._lat
            lon = self._lon
            if lat is None or lon is None or (lat == 0.0 and lon == 0.0):
                self.get_logger().warn('move: no position fix yet')
                return
            yaw = self._yaw
            cosy = math.cos(yaw)
            siny = math.sin(yaw)
            north = f * cosy - r * siny
            east = f * siny + r * cosy
            m_per_deg = 111319.49079327358
            tgt_lat = lat + north / m_per_deg
            tgt_lon = lon + east / (m_per_deg * math.cos(math.radians(lat)))
            # Altitude is a *valid* setpoint field (Z_IGNORE is not set, see
            # _POS_ONLY_MASK), so send the current relative altitude plus the
            # requested vertical offset: u=0 holds altitude, u>0 climbs.
            rel_alt = self._rel_alt if self._rel_alt is not None else 0.0
            master.mav.set_position_target_global_int_send(
                0, 1, 1,
                mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
                _POS_ONLY_MASK,
                int(round(tgt_lat * 1e7)),
                int(round(tgt_lon * 1e7)),
                rel_alt + u,
                0.0, 0.0, 0.0,
                0.0, 0.0, 0.0,
                yaw, 0.0)
            self.get_logger().info(
                'move fwd=%.2f right=%.2f up=%.2f -> tgt(%.7f, %.7f) yaw=%.0fdeg'
                % (f, r, u, tgt_lat, tgt_lon, math.degrees(yaw)))

    # ------------------------------------------------------- Nav2 velocity bridge

    def _nav_cmd_cb(self, msg):
        """Store the latest Nav2 velocity command (geometry_msgs/Twist, base_link)."""
        self._nav_cmd = msg
        self._nav_cmd_time = time.monotonic()

    def _nav_vel_timer_cb(self):
        """Forward the Nav2 velocity to ArduPilot at a fixed rate.

        * fresh cmd_vel (< nav_vel_timeout)         -> forward it
        * stale but inside the hover window          -> send zero velocity so the
          copter stops promptly after Nav2 finishes
        * older than that                            -> stay silent; ArduPilot's
          GUID_TIMEOUT (~3 s) has already zeroed its velocity target
        * suppressed for a few seconds after /mav/move (manual takeover)
        """
        if not self._master_ok():
            return
        if time.monotonic() < self._nav_inhibit_until:
            return
        cmd = self._nav_cmd
        if cmd is None:
            return
        age = time.monotonic() - self._nav_cmd_time
        if age < self._nav_timeout:
            self._send_nav_velocity(cmd.linear.x, cmd.linear.y,
                                    cmd.linear.z, cmd.angular.z)
        elif age < self._nav_timeout + self._nav_hover_window:
            self._send_nav_velocity(0.0, 0.0, 0.0, 0.0)

    def _master_ok(self):
        with self._lock:
            return self._master is not None

    def _send_nav_velocity(self, vx, vy, vz, wz):
        """Send a BODY_NED velocity setpoint (ArduPilot GUIDED velocity control).

        Nav2 commands are base_link FLU (x fwd, y left, z up); ArduPilot
        BODY_NED is FRD (x fwd, y right, z down), so y and z flip sign. Yaw
        rate: Nav2 +ve = CCW, ArduPilot +ve = CW (NED) -> nav_vel_yaw_sign
        (default -1). Position/acceleration fields are ignored via type_mask;
        altitude is held by ArduPilot's position controller (vz ~ 0).
        """
        with self._lock:
            master = self._master
            if master is None:
                return
            mask = _NAV_VEL_MASK
            yaw_rate = 0.0
            if self._nav_use_yaw:
                yaw_rate = self._nav_yaw_sign * wz
            else:
                mask |= mavutil.mavlink.POSITION_TARGET_TYPEMASK_YAW_RATE_IGNORE
            try:
                master.mav.set_position_target_local_ned_send(
                    0, 1, 1,
                    mavutil.mavlink.MAV_FRAME_BODY_NED,
                    mask,
                    0.0, 0.0, 0.0,             # x, y, z (ignored)
                    vx, -vy, -vz,              # vx, vy, vz (body FLU -> FRD)
                    0.0, 0.0, 0.0,             # acceleration (ignored)
                    0.0,                       # yaw (ignored)
                    yaw_rate)                  # yaw rate (rad/s)
            except Exception as e:  # noqa: BLE001
                self.get_logger().warn('nav velocity send failed: %s' % e)

    # --------------------------------------------------------------------- RC

    def _joy_cb(self, msg):
        self._last_joy_time = time.monotonic()
        self._joy_axes = list(msg.axes)

    def _rc_timer_cb(self):
        if not self._rc_enabled:
            return
        if time.monotonic() - self._last_joy_time > self._rc_timeout:
            return
        axes = self._joy_axes
        if axes is None:
            return
        with self._lock:
            master = self._master
            if master is None:
                return

            def pwm(axis):
                if axis is None or axis >= len(axes):
                    return 1500
                v = axes[axis]
                if abs(v) < 0.05:
                    v = 0.0
                return int(round(1500.0 + v * 500.0))

            ch = [1500] * 8
            ch[0] = pwm(self._axes['roll'])
            ch[1] = pwm(self._axes['pitch'])
            ch[2] = pwm(self._axes['throttle'])
            ch[3] = pwm(self._axes['yaw'])
            if self._map_extra:
                for i in range(4):
                    if 4 + i < len(axes):
                        ch[4 + i] = pwm(4 + i)
            master.mav.rc_channels_override_send(1, 1, *ch)


def main(args=None):
    rclpy.init(args=args)
    node = MavlinkCmdNode()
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