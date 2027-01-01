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
    /mav/yaw      (std_msgs/msg/Float32)    in-place yaw turn [deg, + =
                                            clockwise] -> MAV_CMD_CONDITION_YAW
                                            relative offset (planning-failure
                                            recovery from nav_goal_node); the
                                            3-D executor is released first so
                                            its yaw setpoints cannot fight the
                                            turn; GUIDED position hold keeps
                                            the copter in place
    /mav/move     (geometry_msgs/msg/Vector3) body-frame move (fwd, right, up)
                                            -> SET_POSITION_TARGET_GLOBAL_INT
    /traj3d/trajectory (fpv_3d_nav/msg/Trajectory3D)  3-D trajectory executor
                                            input (traj3d_topic) ->
                                            SET_POSITION_TARGET_LOCAL_NED
                                            position streaming; see traj3d_* below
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
    yaw_rate_dps    (double) /mav/yaw in-place turn rate [deg/s] used as
                             MAV_CMD_CONDITION_YAW param2, default 30
                             (0 = ArduPilot default slew rate)
    traj3d_enabled    (bool)   3-D trajectory executor on/off, default true
    traj3d_topic      (str)    Trajectory3D topic consumed,
                               default "/traj3d/trajectory"
    traj3d_setpoint_rate (double) LOCAL_NED setpoint send rate, default 15
    traj3d_timeout    (double) reject trajectories older than this at arrival,
                               default 1.0
    traj3d_min_alt / traj3d_max_alt (double) altitude clamps [m], 0.0 / 15.0
    traj3d_max_horiz  (double) horizontal geofence radius [m], default 50
    traj3d_max_vel    (double) per-cycle setpoint delta clamp [m/s], default 2
    traj3d_use_feedforward (bool) also send trajectory vx/vy/vz, default false
    traj3d_reset_jump (double) cancel on map/TF jump larger than this [m], 3.0
    traj3d_map_frame / traj3d_base_frame (str) TF frames, map / base_link
    traj3d_origin_ned (float[3]) coarse NED offset of the map origin,
        default [0, -2, -0.195] = the vendored plugin's latched
        physics<->SLAM offset (SLAM_MODE_CONTROL.md); see traj3d_executor.py
    traj3d_align_rpy_deg (float[3]) map->NED alignment, default [0,180,-90]
                               (must match rtabmap_gps_node)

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

from geometry_msgs.msg import Vector3
from sensor_msgs.msg import Joy, NavSatFix
from std_msgs.msg import Float32, String
from std_srvs.srv import SetBool, Trigger

from fpv_ardupilot.traj3d_executor import Traj3DExecutorMixin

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


class MavlinkCmdNode(Traj3DExecutorMixin, Node):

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
        # In-place yaw turn rate for /mav/yaw (MAV_CMD_CONDITION_YAW param2).
        self.declare_parameter('yaw_rate_dps', 30.0)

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
        self.create_subscription(Float32, '/mav/yaw', self._yaw_cb, 10)
        self.create_service(SetBool, '/mav/arm', self._arm_srv)
        self.create_service(Trigger, '/mav/land', self._land_srv)

        if self._rc_enabled and self._rc_rate > 0:
            self.create_timer(1.0 / self._rc_rate, self._rc_timer_cb)

        # --- 3-D trajectory executor (Phase A) ---------------------------
        # Streams fpv_3d_nav/msg/Trajectory3D waypoints to ArduPilot as
        # SET_POSITION_TARGET_LOCAL_NED position setpoints (GUIDED). Inert
        # unless something publishes traj3d_topic; see traj3d_executor.py.
        self._traj3d_init()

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
            self._mode = msg.custom_mode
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
        # A manual move takes over from the 3-D trajectory executor (Phase A).
        self._traj3d_cancel('manual /mav/move takeover')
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

    def _yaw_cb(self, msg):
        # In-place yaw turn (planning-failure recovery from nav_goal_node).
        # MAV_CMD_CONDITION_YAW is a COMMAND_INT command:
        #   param1: turn magnitude [deg] (handler requires 0..360)
        #   param2: turn rate [deg/s] (<=0 -> ArduPilot default slew rate)
        #   param3: direction (-1 ccw, +1 cw)
        #   param4: 1 = RELATIVE offset from the current heading
        # ArduPilot executes it via auto_yaw (AutoYaw::Mode::FIXED) while the
        # GUIDED position controller keeps holding the last position target,
        # so the copter rotates in place.
        #
        # Release the 3-D trajectory executor FIRST: while it streams
        # (following/holding) its position setpoints re-command yaw every
        # cycle and would fight the turn. After the cancel no setpoints are
        # streamed and GUIDED holds position on its own.
        deg = float(msg.data)
        if abs(deg) < 1e-6:
            return
        self._traj3d_cancel('in-place yaw command')
        with self._lock:
            master = self._master
            if master is None:
                self.get_logger().warn('yaw: not connected')
                return
            master.mav.command_int_send(
                1, 1,
                mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
                mavutil.mavlink.MAV_CMD_CONDITION_YAW,
                0,                          # current (ignored)
                0,                          # autocontinue
                abs(deg) % 360.0,           # param1: magnitude [deg]
                float(self.get_parameter('yaw_rate_dps').value),  # param2
                1.0 if deg >= 0 else -1.0,  # param3: +cw / -ccw
                1.0,                        # param4: relative
                0, 0, 0.0)                  # x/y/z (ignored)
        self.get_logger().info(
            'yaw: in-place turn %+.0f deg (CONDITION_YAW relative, rate=%.0f '
            'deg/s)' % (deg, float(self.get_parameter('yaw_rate_dps').value)))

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