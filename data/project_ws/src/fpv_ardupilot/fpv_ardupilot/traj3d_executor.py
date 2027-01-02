#!/usr/bin/env python3
"""3-D trajectory executor mixin for mavlink_cmd_node (Phase A).

Streams ``fpv_3d_nav/msg/Trajectory3D`` waypoints to ArduPilot as
``SET_POSITION_TARGET_LOCAL_NED`` setpoints in GUIDED mode
(TRUE_3D_NAVIGATION_PLAN.md C2 / Phase A task A2).

Design notes
------------
- The executor runs *inside* mavlink_cmd_node (this mixin) because that node
  owns the single MAVLink TCP client (SITL streams telemetry only to the first
  client). It is a mixin so the MAVLink plumbing stays in mavlink_cmd_node and
  the executor logic stays isolated/testable.
- Frame conversion uses the shared ``frames.MapToNed`` helper with the same
  latch point and ``align_rpy_deg`` as rtabmap_gps_node, so LOCAL_NED setpoints
  are consistent with the EKF frame the injected SLAM position occupies
  (plan section 2.2). Both nodes latch the first valid map->base_link TF.
- type_mask discipline (do-not-regress): X/Y/Z must stay CLEAR -- ArduPilot
  lumps X|Y|Z into one pos_ignore test, so setting any of them makes the
  handler discard the target (same rule as mavlink_cmd_node._POS_ONLY_MASK).
  Acceleration/yaw-rate bits stay ignored; the yaw bit is cleared only when a
  heading setpoint is sent (forward-only mode).
- Watchdog: fresh trajectory -> stream; completion -> hold final position;
  manual /mav/move, TF/map reset, or disarm -> cancel.

Forward-only (yaw-first) execution -- ``traj3d_forward_only`` (default true)
---------------------------------------------------------------------------
The FPV airframe carries a single FRONT-facing stereo camera: obstacles are
only perceived along the nose direction. Strafing or flying backwards would
point that camera away from the direction of travel and blind the SLAM /
obstacle pipeline. So this executor never translates unless the copter is
already pointed the way it is about to move:

- On accept it turns IN PLACE to face the first leg's heading, then advances.
- While translating it continuously commands yaw = local path tangent, so the
  nose tracks the direction of travel.
- If the heading error grows past ``traj3d_turn_threshold_deg`` (a sharp
  corner / a reversal) it FREEZES the trajectory clock, holds position, turns
  in place to re-align, and only then resumes -- i.e. "turn first, move only
  forward". Sideways/backwards translation relative to the nose is therefore
  not produced.
- After an in-place turn that actually changed the heading, the executor
  additionally holds position for ``traj3d_turn_pause`` seconds (default 1.0)
  before resuming translation: the front camera needs a moment to observe the
  new direction (and SLAM to map it) before the copter commits to the next
  leg. Set to 0 to disable the pause.

The trajectory clock (``_traj_cursor_t``) only advances while actually moving,
so turn-in-place pauses do not skip ahead along the path. The executor also
publishes the expected wall-clock duration on ``/traj3d/duration`` so
nav_goal_node's arrival deadline accounts for the added turn time.

Waypoint (one-by-one) execution -- ``traj3d_mode: waypoint``
------------------------------------------------------------
Instead of streaming interpolated setpoints, the trajectory is decimated
into corner waypoints + the final goal and flown leg by leg: the executor
turns in place to face the leg, sends ONE position target for the current
waypoint, and only advances once the copter is within ``traj3d_wp_accept``
metres of it (arrival polled from the map->base_link TF). Each leg is
therefore a turn -> fly -> arrive cycle; the planner's velocity profile is
discarded and ArduPilot's position controller flies the legs. The per-cycle
setpoint delta clamp is disabled in this mode (the target is a single
distant point; ArduPilot limits its own approach speed). Waypoint mode is
yaw-first regardless of ``traj3d_forward_only``.

The mixin is inert unless something publishes the trajectory topic, so it is
safe to leave enabled (``traj3d_enabled`` default true) even when no 3-D
planner is running.
"""

import bisect
import math

from rclpy.duration import Duration
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from std_msgs.msg import Float32, String
from tf2_ros import Buffer, TransformListener

from fpv_3d_nav.msg import Trajectory3D
from fpv_ardupilot.frames import MapToNed
from pymavlink import mavutil

# ArduPilot Copter GUIDED mode number (custom_mode); matches
# mavlink_cmd_node.FLIGHT_MODES['GUIDED']. Duplicated here to avoid a circular
# import (mavlink_cmd_node imports this mixin).
_GUIDED_MODE = 4

# Position-only SET_POSITION_TARGET type_mask for the LOCAL_NED executor.
# Same discipline as mavlink_cmd_node._POS_ONLY_MASK: X/Y/Z CLEAR (never set
# the *_IGNORE position bits -- ArduPilot lumps X|Y|Z into one pos_ignore test
# and would discard the target); velocity/acceleration/yaw ignored.
_TRAJ3D_POS_MASK = (
    mavutil.mavlink.POSITION_TARGET_TYPEMASK_VX_IGNORE
    | mavutil.mavlink.POSITION_TARGET_TYPEMASK_VY_IGNORE
    | mavutil.mavlink.POSITION_TARGET_TYPEMASK_VZ_IGNORE
    | mavutil.mavlink.POSITION_TARGET_TYPEMASK_AX_IGNORE
    | mavutil.mavlink.POSITION_TARGET_TYPEMASK_AY_IGNORE
    | mavutil.mavlink.POSITION_TARGET_TYPEMASK_AZ_IGNORE
    | mavutil.mavlink.POSITION_TARGET_TYPEMASK_YAW_IGNORE
    | mavutil.mavlink.POSITION_TARGET_TYPEMASK_YAW_RATE_IGNORE
)

# Position + feed-forward velocity mask (Phase A experiment): velocity bits
# cleared so ArduPilot uses them; acceleration/yaw still ignored; X/Y/Z clear.
_TRAJ3D_POS_VEL_MASK = (
    _TRAJ3D_POS_MASK
    & ~mavutil.mavlink.POSITION_TARGET_TYPEMASK_VX_IGNORE
    & ~mavutil.mavlink.POSITION_TARGET_TYPEMASK_VY_IGNORE
    & ~mavutil.mavlink.POSITION_TARGET_TYPEMASK_VZ_IGNORE
)

# Position + absolute yaw mask (forward-only mode): identical to the position
# mask but the YAW_IGNORE bit is cleared so ArduPilot steers the nose to the
# sent heading. X/Y/Z stay CLEAR and the yaw-rate bit stays ignored.
_TRAJ3D_POS_YAW_MASK = (
    _TRAJ3D_POS_MASK
    & ~mavutil.mavlink.POSITION_TARGET_TYPEMASK_YAW_IGNORE
)


def _wrap_pi(a):
    """Wrap an angle to (-pi, pi]."""
    while a > math.pi:
        a -= 2.0 * math.pi
    while a <= -math.pi:
        a += 2.0 * math.pi
    return a


class Traj3DExecutorMixin:
    """LOCAL_NED position-streaming executor mixed into MavlinkCmdNode.

    Relies on host-node attributes set up by MavlinkCmdNode: ``self._master``,
    ``self._lock``, ``self._armed``, ``self._yaw`` (ATTITUDE). Adds
    ``self._mode`` (tracked from heartbeats) to gate on GUIDED.
    """

    # -- setup -----------------------------------------------------------

    def _traj3d_init(self):
        """Declare params, TF, subscription and timers. Call from __init__."""
        # State is always initialised (even when disabled) so the /mav/move and
        # velocity-bridge hooks in mavlink_cmd_node can reference it safely.
        self._mode = None
        self._traj = None
        self._traj_state = 'idle'          # idle | following | holding
        self._traj_t0 = None               # rclpy Time of trajectory t=0
        self._traj_hold_pos = None
        self._traj3d_last_tf = None
        self._traj3d_last_setpoint = None

        # Forward-only execution state.
        self._traj_cursor_t = 0.0          # trajectory time (frozen while turning)
        self._traj_phase = 'turn'          # turn | settle | move
        self._traj_move_wall = None        # wall clock of last moving cycle
        self._traj_turn_since = None       # when the current in-place turn began
        self._traj_settle_since = None     # when the post-turn hold began
        self._traj_turn_entry_err = None   # |yaw err| when the turn began
        self._traj_last_yaw = None         # last commanded yaw (rad, NED)

        # Waypoint (one-by-one) execution state.
        self._traj_wps = None              # list of NED waypoints (goal last)
        self._traj_wp_idx = 0              # index of the active waypoint
        self._traj_wp_sent = False         # target for current wp already sent
        self._traj_leg_since = None        # when the current leg began

        self.declare_parameter('traj3d_enabled', True)
        self.declare_parameter('traj3d_topic', '/traj3d/trajectory')
        self.declare_parameter('traj3d_setpoint_rate', 15.0)
        self.declare_parameter('traj3d_timeout', 1.0)
        self.declare_parameter('traj3d_min_alt', 0.0)
        self.declare_parameter('traj3d_max_alt', 15.0)
        self.declare_parameter('traj3d_max_horiz', 50.0)
        self.declare_parameter('traj3d_max_vel', 2.0)
        self.declare_parameter('traj3d_use_feedforward', False)
        self.declare_parameter('traj3d_reset_jump', 3.0)
        self.declare_parameter('traj3d_map_frame', 'map')
        self.declare_parameter('traj3d_base_frame', 'base_link')
        # --- forward-only (yaw-first) tuning ----------------------------
        # Master switch. When false the executor falls back to the legacy
        # wall-clock position streaming with yaw ignored (sideways flight
        # allowed) -- kept only as an escape hatch / A-B comparison.
        self.declare_parameter('traj3d_forward_only', True)
        # Turn-in-place is considered "aligned" once |yaw error| <= this [deg].
        self.declare_parameter('traj3d_turn_align_deg', 10.0)
        # While moving, freeze + turn in place once |yaw error| exceeds this
        # (sharp corner / reversal). Must be > turn_align_deg (hysteresis).
        self.declare_parameter('traj3d_turn_threshold_deg', 30.0)
        # After an in-place turn that changed the heading, hold position for
        # this long [s] before resuming forward flight, so the front camera
        # can observe (and SLAM map) the new direction first. 0 disables.
        self.declare_parameter('traj3d_turn_pause', 1.0)
        # Look-ahead distance [m] used to compute the local path tangent (yaw).
        self.declare_parameter('traj3d_heading_lookahead', 0.5)
        # Assumed yaw rate [deg/s] used only to ESTIMATE the extra turn time for
        # the published /traj3d/duration (nav_goal deadline). Conservative value.
        self.declare_parameter('traj3d_yaw_rate_dps', 60.0)
        # Abort (cancel) if a single in-place turn takes longer than this [s].
        self.declare_parameter('traj3d_yaw_timeout', 10.0)
        # --- waypoint (one-by-one) execution -------------------------------
        # traj3d_mode: 'stream' = wall-clock interpolation streaming (default);
        # 'waypoint' = decimate the trajectory into corner waypoints + the goal
        # and fly leg by leg: ONE position target per leg, sent only after the
        # previous waypoint was reached (arrival within traj3d_wp_accept [m],
        # polled from the map->base_link TF). Waypoint mode is yaw-first.
        self.declare_parameter('traj3d_mode', 'stream')
        # Arrival radius around a waypoint [m] (3-D distance).
        self.declare_parameter('traj3d_wp_accept', 0.3)
        # A sample becomes a corner waypoint when the heading turned at least
        # this much [deg] since the last kept waypoint.
        self.declare_parameter('traj3d_corner_deg', 25.0)
        # Abort (cancel) if a single leg takes longer than this [s].
        self.declare_parameter('traj3d_leg_timeout', 60.0)
        # Assumed leg cruise speed [m/s], used ONLY for the /traj3d/duration
        # estimate in waypoint mode.
        self.declare_parameter('traj3d_wp_speed', 1.0)
        self.declare_parameter('traj3d_duration_topic', '/traj3d/duration')
        # Calibrated frame offset for the ardupilot.sdf world: the vendored
        # ArduPilotPlugin latches the physics<->SLAM offset (observed
        # (0, -2, -0.195); see SLAM_MODE_CONTROL.md) because the SLAM map
        # origin is not the SITL home. GPS injection runs the EKF/LOCAL_NED
        # frame at SLAM + offset, so absolute LOCAL_NED commands must add the
        # same offset or the copter flies ~2 m off its planned map positions.
        # Re-latch and update this (or override the parameter) if the world changes.
        self.declare_parameter('traj3d_origin_ned', [0.0, -2.0, -0.195])
        self.declare_parameter('traj3d_align_rpy_deg', [0.0, 180.0, -90.0])

        self._traj3d_enabled = bool(self.get_parameter('traj3d_enabled').value)
        self._traj3d_topic = str(self.get_parameter('traj3d_topic').value)
        self._traj3d_rate = float(self.get_parameter('traj3d_setpoint_rate').value)
        self._traj3d_timeout = float(self.get_parameter('traj3d_timeout').value)
        self._traj3d_min_alt = float(self.get_parameter('traj3d_min_alt').value)
        self._traj3d_max_alt = float(self.get_parameter('traj3d_max_alt').value)
        self._traj3d_max_horiz = float(self.get_parameter('traj3d_max_horiz').value)
        self._traj3d_max_vel = float(self.get_parameter('traj3d_max_vel').value)
        self._traj3d_use_ff = bool(
            self.get_parameter('traj3d_use_feedforward').value)
        self._traj3d_reset_jump = float(
            self.get_parameter('traj3d_reset_jump').value)
        self._traj3d_map_frame = str(self.get_parameter('traj3d_map_frame').value)
        self._traj3d_base_frame = str(
            self.get_parameter('traj3d_base_frame').value)
        # forward-only tuning
        self._traj_forward_only = bool(
            self.get_parameter('traj3d_forward_only').value)
        self._traj_turn_align = math.radians(
            float(self.get_parameter('traj3d_turn_align_deg').value))
        self._traj_turn_thresh = math.radians(
            float(self.get_parameter('traj3d_turn_threshold_deg').value))
        if self._traj_turn_thresh <= self._traj_turn_align:
            self.get_logger().warn(
                'traj3d: turn_threshold_deg (%.1f) <= turn_align_deg (%.1f); '
                'clamping threshold above align'
                % (math.degrees(self._traj_turn_thresh),
                   math.degrees(self._traj_turn_align)))
            self._traj_turn_thresh = self._traj_turn_align + math.radians(5.0)
        self._traj_turn_pause = float(
            self.get_parameter('traj3d_turn_pause').value)
        self._traj_lookahead = float(
            self.get_parameter('traj3d_heading_lookahead').value)
        self._traj_yaw_rate = math.radians(
            float(self.get_parameter('traj3d_yaw_rate_dps').value))
        self._traj_yaw_timeout = float(
            self.get_parameter('traj3d_yaw_timeout').value)
        # waypoint (one-by-one) mode
        self._traj_mode = str(
            self.get_parameter('traj3d_mode').value).strip().lower()
        if self._traj_mode not in ('stream', 'waypoint'):
            self.get_logger().warn(
                'traj3d: unknown traj3d_mode "%s" -- falling back to stream'
                % self._traj_mode)
            self._traj_mode = 'stream'
        self._traj_wp_accept = float(
            self.get_parameter('traj3d_wp_accept').value)
        self._traj_corner_rad = math.radians(
            float(self.get_parameter('traj3d_corner_deg').value))
        self._traj_leg_timeout = float(
            self.get_parameter('traj3d_leg_timeout').value)
        self._traj_wp_speed = float(
            self.get_parameter('traj3d_wp_speed').value)
        self._traj_duration_topic = str(
            self.get_parameter('traj3d_duration_topic').value)
        _org = self.get_parameter('traj3d_origin_ned').value
        _align = self.get_parameter('traj3d_align_rpy_deg').value
        self._traj3d_xform = MapToNed(
            origin_ned=(_org[0], _org[1], _org[2]),
            align_rpy_deg=(_align[0], _align[1], _align[2]))

        if not (self._traj3d_enabled and self._traj3d_topic):
            return

        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)

        # Match the publisher QoS (RELIABLE + TRANSIENT_LOCAL) so a latched
        # trajectory is delivered to late subscribers (plan section 4.4).
        qos = QoSProfile(depth=10,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(Trajectory3D, self._traj3d_topic,
                                 self._traj3d_traj_cb, qos)
        self.create_timer(1.0 / max(self._traj3d_rate, 1.0),
                          self._traj3d_timer_cb)
        # Latch the map origin early (first map->base_link TF) so it matches
        # rtabmap_gps_node's latch; also seeds the reset-detection baseline.
        self.create_timer(0.5, self._traj3d_tf_cb)

        # Expected wall-clock duration of the active trajectory (turns included)
        # so nav_goal_node's arrival deadline is not too tight. TRANSIENT_LOCAL
        # so a subscriber that joins late still gets the latest value.
        self._traj_duration_pub = self.create_publisher(
            Float32, self._traj_duration_topic, qos)

        self.get_logger().info(
            '3-D trajectory executor: %s -> SET_POSITION_TARGET_LOCAL_NED '
            '(LOCAL_NED position) @ %.0f Hz, feedforward=%s, forward_only=%s, '
            'mode=%s'
            % (self._traj3d_topic, self._traj3d_rate, self._traj3d_use_ff,
               self._traj_forward_only, self._traj_mode))

    # -- callbacks -------------------------------------------------------

    def _traj3d_tf_cb(self):
        """Low-rate TF timer: latch the map origin, keep a reset baseline."""
        try:
            tf = self._tf_buffer.lookup_transform(
                self._traj3d_map_frame, self._traj3d_base_frame,
                Time(), timeout=Duration(seconds=0.05))
        except Exception:
            return  # TF not available yet (RTAB-Map still starting)
        p = (tf.transform.translation.x, tf.transform.translation.y,
             tf.transform.translation.z)
        if self._traj3d_xform.latch(p):
            self.get_logger().info(
                'traj3d: latched map origin at base_link (%.3f, %.3f, %.3f)'
                % self._traj3d_xform.p0)
        if self._traj_state != 'following':
            self._traj3d_last_tf = p

    def _traj3d_traj_cb(self, msg):
        """Validate an incoming Trajectory3D, transform to NED, start follow."""
        if not self._traj3d_enabled:
            return
        frame = msg.header.frame_id
        if frame and frame != self._traj3d_map_frame:
            self.get_logger().warn(
                'traj3d: ignoring trajectory in frame "%s" (expected "%s")'
                % (frame, self._traj3d_map_frame))
            return
        n = len(msg.time_sec)
        if n == 0 or len(msg.x) != n or len(msg.y) != n or len(msg.z) != n:
            self.get_logger().warn(
                'traj3d: malformed trajectory (n_t=%d n_x=%d n_y=%d n_z=%d)'
                % (n, len(msg.x), len(msg.y), len(msg.z)))
            return
        for i in range(1, n):
            if msg.time_sec[i] < msg.time_sec[i - 1]:
                self.get_logger().warn(
                    'traj3d: non-monotonic time_sec at index %d; rejecting' % i)
                return
        if not self._armed:
            self.get_logger().warn('traj3d: rejecting trajectory -- not armed')
            return
        if self._mode != _GUIDED_MODE:
            self.get_logger().warn(
                'traj3d: rejecting trajectory -- not in GUIDED (mode=%s)'
                % self._mode)
            return
        if not self._traj3d_xform.latched:
            self.get_logger().warn(
                'traj3d: rejecting trajectory -- map origin not latched '
                '(no map->base_link TF yet)')
            return

        now = self.get_clock().now()
        t0 = Time.from_msg(msg.header.stamp)
        age = (now - t0).nanoseconds * 1e-9
        if age > self._traj3d_timeout:
            self.get_logger().warn(
                'traj3d: ignoring stale trajectory (age %.1f s > %.1f s)'
                % (age, self._traj3d_timeout))
            return
        if age < -self._traj3d_timeout:
            self.get_logger().warn(
                'traj3d: ignoring trajectory stamped %.1f s in the future '
                '(clock-domain mismatch -- is the publisher on sim time?)'
                % (-age))
            return

        # Transform map -> NED once; store the NED trajectory for streaming.
        has_vel = (len(msg.vx) == n and len(msg.vy) == n and len(msg.vz) == n
                   and any(abs(v) > 1e-9
                           for v in list(msg.vx) + list(msg.vy) + list(msg.vz)))
        ned = []
        vel = [] if has_vel else None
        for i in range(n):
            ned.append(self._traj3d_xform.to_ned(
                (msg.x[i], msg.y[i], msg.z[i])))
            if has_vel:
                vel.append(self._traj3d_xform.to_ned_velocity(
                    (msg.vx[i], msg.vy[i], msg.vz[i])))
        self._traj = {
            't': list(msg.time_sec),
            'ned': ned,
            'vel': vel,
            't_end': msg.time_sec[-1],
            'planner': msg.planner,
            'yaw': None,
        }

        # Forward-only: precompute the per-sample heading (local path tangent)
        # and reset the turn/move state machine.
        if self._traj_forward_only:
            self._traj['yaw'] = self._traj3d_compute_headings(
                ned, self._traj_lookahead)

        # Waypoint mode: decimate the dense path into corner waypoints + the
        # final goal; execution flies them one by one (turn -> send target ->
        # wait for arrival -> next).
        if self._traj_mode == 'waypoint':
            self._traj_wps = self._traj3d_decimate(ned)
            self._traj_wp_idx = 0
            self._traj_wp_sent = False
            self._traj_leg_since = None

        self._traj_t0 = t0
        self._traj_cursor_t = 0.0
        self._traj_phase = 'turn'
        self._traj_move_wall = None
        self._traj_turn_since = now
        self._traj_settle_since = None
        self._traj_turn_entry_err = None
        self._traj_last_yaw = None
        self._traj_state = 'following'
        self._traj3d_last_tf = None       # re-baseline for reset detection
        self._traj3d_last_setpoint = None

        self._traj3d_publish_duration()
        self.get_logger().info(
            'traj3d: accepted %s trajectory -- %d samples, %.1f s, '
            'max_vel=%.2f m/s, feedforward=%s, forward_only=%s'
            % (msg.planner or '?', n, msg.time_sec[-1], msg.max_vel, has_vel,
               self._traj_forward_only))

    def _traj3d_timer_cb(self):
        """Stream interpolated setpoints (or hold) at setpoint_rate."""
        if not self._traj3d_enabled:
            return
        state = self._traj_state
        if state == 'idle' or self._traj is None:
            return
        if not self._armed:
            self._traj3d_cancel('copter disarmed')
            return
        if state == 'following':
            if self._traj_mode == 'waypoint':
                self._traj3d_follow_waypoint()
            elif self._traj_forward_only:
                self._traj3d_follow_forward()
            else:
                self._traj3d_follow()
        elif state == 'holding':
            yaw = (self._traj_last_yaw
                   if (self._traj_forward_only
                       or self._traj_mode == 'waypoint') else None)
            self._traj3d_send(self._traj_hold_pos, None, yaw)

    # -- follow / hold ---------------------------------------------------

    def _traj3d_check_reset(self):
        """TF / map-reset discontinuity detection.

        A jump far larger than any physical motion between two setpoint cycles
        means the SLAM map was reset/re-anchored, so the stored NED trajectory
        is no longer valid. Returns True if the trajectory was cancelled.
        """
        try:
            tf = self._tf_buffer.lookup_transform(
                self._traj3d_map_frame, self._traj3d_base_frame,
                Time(), timeout=Duration(seconds=0.02))
            p = (tf.transform.translation.x, tf.transform.translation.y,
                 tf.transform.translation.z)
        except Exception:
            p = None
        if p is not None and self._traj3d_last_tf is not None:
            jump = math.dist(p, self._traj3d_last_tf)
            if jump > self._traj3d_reset_jump:
                self.get_logger().warn(
                    'traj3d: map/TF discontinuity (%.2f m jump) -- cancelling '
                    'and re-latching' % jump)
                self._traj3d_cancel('map/TF reset')
                self._traj3d_xform.reset()
                return True
        if p is not None:
            self._traj3d_last_tf = p
        return False

    def _traj3d_follow(self):
        """Legacy wall-clock position streaming (yaw ignored, sideways allowed)."""
        traj = self._traj
        if self._traj3d_check_reset():
            return

        t_traj = max(0.0, (self.get_clock().now()
                           - self._traj_t0).nanoseconds * 1e-9)
        pos, vel = self._traj3d_interp(traj, t_traj)
        pos = self._traj3d_clamp(pos)
        self._traj3d_send(pos, vel)
        if t_traj >= traj['t_end']:
            self._traj_state = 'holding'
            self._traj_hold_pos = pos
            self.get_logger().info(
                'traj3d: trajectory complete (%.1f s, planner=%s) -- holding '
                'final position' % (traj['t_end'], traj['planner']))

    def _traj3d_follow_forward(self):
        """Forward-only execution: turn in place to face travel, then advance.

        The trajectory clock only advances while moving. When the heading error
        exceeds the turn threshold (sharp corner / reversal) the clock freezes,
        the copter holds position and yaws in place, and translation resumes
        only once aligned -- so the copter never strafes or flies backwards.
        """
        traj = self._traj
        if self._traj3d_check_reset():
            return

        actual_yaw = self._yaw if self._yaw is not None else 0.0
        desired_yaw = self._traj3d_yaw_at(traj, self._traj_cursor_t)
        err = _wrap_pi(desired_yaw - actual_yaw)
        now = self.get_clock().now()

        if self._traj_phase == 'settle':
            # --- HOLD AFTER TURN: the front camera observes the new
            # direction (and SLAM maps it) before we commit to the next
            # leg. Position + heading are held; the trajectory clock
            # stays frozen. ---
            pos = self._traj3d_clamp(
                self._traj3d_interp(traj, self._traj_cursor_t)[0])
            self._traj3d_send(pos, None, desired_yaw)
            self._traj_last_yaw = desired_yaw
            if abs(err) > self._traj_turn_thresh:
                # pushed off heading while holding -> turn again
                self._traj_phase = 'turn'
                self._traj_turn_since = now
                self._traj_turn_entry_err = abs(err)
            else:
                held = ((now - self._traj_settle_since).nanoseconds * 1e-9
                        if self._traj_settle_since is not None else 0.0)
                if held >= self._traj_turn_pause:
                    self._traj_phase = 'move'
                    self._traj_move_wall = now
                    self.get_logger().info(
                        'traj3d: post-turn hold done (%.1f s) -- moving '
                        'forward' % held)
        elif self._traj_phase != 'move' or abs(err) > self._traj_turn_thresh:
            # --- TURN IN PLACE (freeze the trajectory clock) ---
            if self._traj_phase != 'turn':
                self._traj_phase = 'turn'
                self._traj_turn_since = now
                self._traj_turn_entry_err = abs(err)
            elif self._traj_turn_entry_err is None:
                self._traj_turn_entry_err = abs(err)
            pos = self._traj3d_clamp(
                self._traj3d_interp(traj, self._traj_cursor_t)[0])
            self._traj3d_send(pos, None, desired_yaw)
            self._traj_last_yaw = desired_yaw
            # Safety: abort if a single in-place turn drags on.
            if self._traj_turn_since is not None:
                elapsed = (now - self._traj_turn_since).nanoseconds * 1e-9
                if elapsed > self._traj_yaw_timeout:
                    self._traj3d_cancel(
                        'yaw align timeout (%.1f s, err=%.0f deg)'
                        % (elapsed, math.degrees(err)))
                    return
            # Aligned -> if the turn actually changed the heading, hold
            # briefly (traj3d_turn_pause) so the camera can observe the new
            # direction first; otherwise resume forward motion at once.
            if abs(err) <= self._traj_turn_align:
                turned = (self._traj_turn_entry_err is not None
                          and self._traj_turn_entry_err
                          > self._traj_turn_align)
                if turned and self._traj_turn_pause > 0.0:
                    self._traj_phase = 'settle'
                    self._traj_settle_since = now
                    self._traj_turn_since = None
                    self.get_logger().info(
                        'traj3d: aligned (err=%.0f deg, turned %.0f deg) -- '
                        'holding %.1f s for camera observation'
                        % (math.degrees(err),
                           math.degrees(self._traj_turn_entry_err),
                           self._traj_turn_pause))
                else:
                    self._traj_phase = 'move'
                    self._traj_move_wall = now
                    self._traj_turn_since = None
                    self._traj_turn_entry_err = None
                    self.get_logger().info(
                        'traj3d: aligned (err=%.0f deg) -- moving forward'
                        % math.degrees(err))
        else:
            # --- MOVE FORWARD (advance the trajectory clock) ---
            self._traj_phase = 'move'
            if self._traj_move_wall is None:
                self._traj_move_wall = now
            dt = (now - self._traj_move_wall).nanoseconds * 1e-9
            self._traj_move_wall = now
            self._traj_cursor_t = min(traj['t_end'],
                                      self._traj_cursor_t + dt)
            pos = self._traj3d_clamp(
                self._traj3d_interp(traj, self._traj_cursor_t)[0])
            self._traj3d_send(pos, None, desired_yaw)
            self._traj_last_yaw = desired_yaw
            if self._traj_cursor_t >= traj['t_end'] - 1e-9:
                self._traj_state = 'holding'
                self._traj_hold_pos = pos
                wall = ((now - self._traj_t0).nanoseconds * 1e-9
                        if self._traj_t0 is not None else 0.0)
                self.get_logger().info(
                    'traj3d: forward-only trajectory complete (traj %.1f s, '
                    'wall %.1f s, planner=%s) -- holding final position'
                    % (traj['t_end'], wall, traj['planner']))

    def _traj3d_follow_waypoint(self):
        """Waypoint (one-by-one) execution: turn to face the leg, send ONE
        position target, wait for arrival, then the next waypoint.

        No interpolation and no trajectory clock: ArduPilot's position
        controller flies each leg; the executor advances only when the copter
        is within ``traj3d_wp_accept`` of the active waypoint (polled from the
        map->base_link TF). Yaw-first: the nose faces the leg direction
        before the target is sent, with the post-turn observation pause."""
        traj = self._traj
        if self._traj3d_check_reset():
            return
        if traj is None or self._traj_state != 'following':
            return  # cancelled / not following (timer normally guards this)
        wps = self._traj_wps
        if not wps:
            self._traj_state = 'holding'
            self._traj_hold_pos = self._traj3d_clamp(traj['ned'][-1])
            return

        now = self.get_clock().now()
        idx = self._traj_wp_idx
        wp = wps[idx]

        # Current position (NED) from the TF baseline refreshed by the reset
        # check; without TF we cannot hold or check arrival -- skip the cycle.
        cur_map = self._traj3d_last_tf
        if cur_map is None:
            return
        cur_ned = self._traj3d_xform.to_ned(cur_map)

        actual_yaw = self._yaw if self._yaw is not None else 0.0
        # Leg direction: previous waypoint (or current position) -> wp.
        prev = wps[idx - 1] if idx > 0 else cur_ned
        dx = wp[0] - prev[0]
        dy = wp[1] - prev[1]
        if dx * dx + dy * dy > 1e-9:
            desired_yaw = math.atan2(dy, dx)
        else:
            desired_yaw = (self._traj_last_yaw
                           if self._traj_last_yaw is not None
                           else actual_yaw)
        err = _wrap_pi(desired_yaw - actual_yaw)
        hold_pos = self._traj3d_clamp(cur_ned)

        if self._traj_phase == 'settle':
            # --- POST-TURN OBSERVATION PAUSE: hold position + heading so
            # the front camera can map the new direction before committing.
            self._traj3d_send(hold_pos, None, desired_yaw)
            self._traj_last_yaw = desired_yaw
            if abs(err) > self._traj_turn_thresh:
                self._traj_phase = 'turn'
                self._traj_turn_since = now
                self._traj_turn_entry_err = abs(err)
            else:
                held = ((now - self._traj_settle_since).nanoseconds * 1e-9
                        if self._traj_settle_since is not None else 0.0)
                if held >= self._traj_turn_pause:
                    self._traj_phase = 'move'
                    self._traj3d_wp_send(now, desired_yaw)
            return

        if self._traj_phase != 'move' or abs(err) > self._traj_turn_thresh:
            # --- TURN IN PLACE toward the leg direction ---
            if self._traj_phase != 'turn':
                self._traj_phase = 'turn'
                self._traj_turn_since = now
                self._traj_turn_entry_err = abs(err)
            elif self._traj_turn_entry_err is None:
                self._traj_turn_entry_err = abs(err)
            self._traj3d_send(hold_pos, None, desired_yaw)
            self._traj_last_yaw = desired_yaw
            if self._traj_turn_since is not None:
                elapsed = (now - self._traj_turn_since).nanoseconds * 1e-9
                if elapsed > self._traj_yaw_timeout:
                    self._traj3d_cancel(
                        'yaw align timeout (%.1f s, err=%.0f deg)'
                        % (elapsed, math.degrees(err)))
                    return
            if abs(err) <= self._traj_turn_align:
                turned = (self._traj_turn_entry_err is not None
                          and self._traj_turn_entry_err
                          > self._traj_turn_align)
                if turned and self._traj_turn_pause > 0.0:
                    self._traj_phase = 'settle'
                    self._traj_settle_since = now
                    self._traj_turn_since = None
                    self.get_logger().info(
                        'traj3d: aligned (err=%.0f deg, turned %.0f deg) -- '
                        'holding %.1f s for camera observation'
                        % (math.degrees(err),
                           math.degrees(self._traj_turn_entry_err),
                           self._traj_turn_pause))
                else:
                    self._traj_phase = 'move'
                    self._traj_turn_since = None
                    self._traj_turn_entry_err = None
                    self._traj3d_wp_send(now, desired_yaw)
            return

        # --- MOVE: the single leg target is out; poll for arrival ---
        d = math.dist(cur_ned, wp)
        if d <= self._traj_wp_accept:
            self._traj_wp_idx = idx + 1
            self._traj_wp_sent = False
            self._traj_leg_since = None
            if self._traj_wp_idx >= len(wps):
                self._traj_state = 'holding'
                self._traj_hold_pos = self._traj3d_clamp(wp)
                wall = ((now - self._traj_t0).nanoseconds * 1e-9
                        if self._traj_t0 is not None else 0.0)
                self.get_logger().info(
                    'traj3d: waypoint execution complete (%d legs, wall '
                    '%.1f s, planner=%s) -- holding final position'
                    % (len(wps), wall, traj['planner']))
            else:
                self._traj_phase = 'turn'
                self._traj_turn_since = now
                self._traj_turn_entry_err = None
                self.get_logger().info(
                    'traj3d: waypoint %d/%d reached (%.2f m) -- turning to '
                    'next leg' % (idx + 1, len(wps), d))
            return
        # Leg timeout safety net (wind, obstruction, bad target).
        if self._traj_leg_since is not None:
            elapsed = (now - self._traj_leg_since).nanoseconds * 1e-9
            if elapsed > self._traj_leg_timeout:
                self._traj3d_cancel(
                    'leg %d/%d timeout (%.1f s, %.2f m from target)'
                    % (idx + 1, len(wps), elapsed, d))

    def _traj3d_wp_send(self, now, yaw):
        """Send the ONE position target for the active waypoint (leg start)."""
        wp = self._traj_wps[self._traj_wp_idx]
        self._traj3d_send(self._traj3d_clamp(wp), None, yaw)
        self._traj_last_yaw = yaw
        if not self._traj_wp_sent:
            self._traj_wp_sent = True
            self._traj_leg_since = now
        self.get_logger().info(
            'traj3d: leg %d/%d target sent (NED %.2f %.2f %.2f, yaw %.0f '
            'deg)' % (self._traj_wp_idx + 1, len(self._traj_wps),
                      wp[0], wp[1], wp[2], math.degrees(yaw)))

    def _traj3d_cancel(self, reason):
        """Abort the active trajectory and return to idle."""
        if self._traj_state != 'idle':
            self.get_logger().info('traj3d: cancelled (%s)' % reason)
        self._traj_state = 'idle'
        self._traj = None
        self._traj_t0 = None
        self._traj_hold_pos = None
        self._traj3d_last_setpoint = None
        self._traj_cursor_t = 0.0
        self._traj_phase = 'turn'
        self._traj_move_wall = None
        self._traj_turn_since = None
        self._traj_settle_since = None
        self._traj_turn_entry_err = None
        self._traj_last_yaw = None
        self._traj_wps = None
        self._traj_wp_idx = 0
        self._traj_wp_sent = False
        self._traj_leg_since = None

    # -- helpers ---------------------------------------------------------

    @staticmethod
    def _traj3d_interp(traj, t):
        """Linear interpolation of the NED trajectory at time ``t`` (s)."""
        ts = traj['t']
        ned = traj['ned']
        vel = traj['vel']
        n = len(ts)
        if t <= ts[0]:
            return ned[0], (vel[0] if vel else None)
        if t >= ts[-1]:
            return ned[-1], (vel[-1] if vel else None)
        i = bisect.bisect_right(ts, t) - 1
        i = max(0, min(i, n - 2))
        dt = ts[i + 1] - ts[i]
        frac = (t - ts[i]) / dt if dt > 1e-9 else 0.0
        p0, p1 = ned[i], ned[i + 1]
        pos = (p0[0] + (p1[0] - p0[0]) * frac,
               p0[1] + (p1[1] - p0[1]) * frac,
               p0[2] + (p1[2] - p0[2]) * frac)
        v = None
        if vel:
            v0, v1 = vel[i], vel[i + 1]
            v = (v0[0] + (v1[0] - v0[0]) * frac,
                 v0[1] + (v1[1] - v0[1]) * frac,
                 v0[2] + (v1[2] - v0[2]) * frac)
        return pos, v

    def _traj3d_decimate(self, ned):
        """Reduce a dense NED path to corner waypoints + the final goal.

        A sample is kept when the horizontal heading changed by at least
        ``traj3d_corner_deg`` since the last kept waypoint (or the sample is
        the path end). The start is NOT a waypoint (the copter is already
        there); the goal always is. Returns a list of NED positions."""
        if not ned:
            return []
        wps = []
        last = ned[0]
        ref_heading = None
        for i in range(1, len(ned)):
            p = ned[i]
            dx = p[0] - last[0]
            dy = p[1] - last[1]
            if dx * dx + dy * dy > 1e-9:
                h = math.atan2(dy, dx)
                if ref_heading is None:
                    ref_heading = h
                elif abs(_wrap_pi(h - ref_heading)) >= self._traj_corner_rad:
                    wps.append(last)
                    last = p
                    ref_heading = h
                    continue
            last = p
        wps.append(ned[-1])
        return wps

    @staticmethod
    def _traj3d_compute_headings(ned, lookahead):
        """Per-sample yaw (rad, NED atan2(dy, dx)) looking ``lookahead`` metres
        ahead along the path. Straight segments yield a constant heading; the
        look-ahead smooths corners. Degenerate (vertical) steps keep the prior
        heading."""
        n = len(ned)
        headings = [0.0] * n
        prev = 0.0
        for i in range(n):
            px, py, _pz = ned[i]
            acc = 0.0
            j = i
            while j < n - 1 and acc < lookahead:
                dx = ned[j + 1][0] - ned[j][0]
                dy = ned[j + 1][1] - ned[j][1]
                dz = ned[j + 1][2] - ned[j][2]
                acc += math.sqrt(dx * dx + dy * dy + dz * dz)
                j += 1
            dx = ned[j][0] - px
            dy = ned[j][1] - py
            if dx * dx + dy * dy > 1e-12:
                prev = math.atan2(dy, dx)
            headings[i] = prev
        return headings

    @staticmethod
    def _traj3d_yaw_at(traj, t):
        """Heading of the trajectory sample nearest to time ``t``."""
        yaws = traj.get('yaw')
        if not yaws:
            return 0.0
        ts = traj['t']
        i = bisect.bisect_right(ts, t) - 1
        i = max(0, min(i, len(ts) - 1))
        # snap to the nearer of i / i+1
        if i < len(ts) - 1 and (ts[i + 1] - t) < (t - ts[i]):
            i += 1
        return yaws[i]

    def _traj3d_publish_duration(self):
        """Publish the expected wall-clock duration (turns included) so
        nav_goal_node's arrival deadline accounts for the added turn time."""
        traj = self._traj
        if traj is None:
            return
        t_end = traj['t_end']
        if self._traj_mode == 'waypoint':
            # Waypoint mode: legs flown at traj3d_wp_speed, one turn + settle
            # pause per leg (the trajectory's own time profile is discarded).
            wps = self._traj_wps or []
            dist = 0.0
            prev = traj['ned'][0]
            for wp in wps:
                dist += math.dist(prev, wp)
                prev = wp
            speed = max(self._traj_wp_speed, 0.1)
            expected = dist / speed
            yaw_rate = max(self._traj_yaw_rate, 1e-3)
            if wps:
                # Per-leg headings: leg 0 from the trajectory start, leg i
                # from waypoint i-1 to i. Turn time = heading change / rate.
                legs = [traj['ned'][0]] + list(wps)
                heads = []
                for i in range(1, len(legs)):
                    dx = legs[i][0] - legs[i - 1][0]
                    dy = legs[i][1] - legs[i - 1][1]
                    heads.append(math.atan2(dy, dx)
                                 if dx * dx + dy * dy > 1e-9 else None)
                heads = [h for h in heads if h is not None]
                if heads:
                    expected += abs(_wrap_pi(heads[0]
                                             - (self._yaw or 0.0))) / yaw_rate
                    for i in range(1, len(heads)):
                        expected += abs(_wrap_pi(heads[i]
                                                 - heads[i - 1])) / yaw_rate
                if self._traj_turn_pause > 0.0:
                    expected += len(wps) * self._traj_turn_pause
            expected += 2.0  # settle / margin
            try:
                self._traj_duration_pub.publish(Float32(data=float(expected)))
            except Exception as e:            # noqa: BLE001
                self.get_logger().warn(
                    'traj3d: duration publish failed: %s' % e)
            return
        expected = t_end
        if self._traj_forward_only and traj.get('yaw'):
            yaws = traj['yaw']
            yaw_rate = max(self._traj_yaw_rate, 1e-3)
            # initial in-place turn to the first heading
            init = abs(_wrap_pi(yaws[0] - (self._yaw or 0.0)))
            expected += init / yaw_rate
            # total heading change along the path (generous upper bound on the
            # extra turn time; smooth curves partially overlap with translation)
            total = 0.0
            for i in range(1, len(yaws)):
                total += abs(_wrap_pi(yaws[i] - yaws[i - 1]))
            expected += total / yaw_rate
            # post-turn settle pauses: one per turn episode (an episode =
            # cumulative heading change crossing the turn threshold; smooth
            # curves accumulate without freezing, so this is an estimate)
            if self._traj_turn_pause > 0.0:
                n_episodes = 0
                acc = 0.0
                for i in range(1, len(yaws)):
                    acc += abs(_wrap_pi(yaws[i] - yaws[i - 1]))
                    if acc >= self._traj_turn_thresh:
                        n_episodes += 1
                        acc = 0.0
                if init > self._traj_turn_align:
                    n_episodes += 1
                expected += n_episodes * self._traj_turn_pause
            expected += 2.0  # settle / margin
        try:
            self._traj_duration_pub.publish(Float32(data=float(expected)))
        except Exception as e:            # noqa: BLE001
            self.get_logger().warn('traj3d: duration publish failed: %s' % e)

    def _traj3d_clamp(self, pos):
        """Apply altitude + horizontal-bound clamps to a NED setpoint."""
        x, y, z = pos
        ox, oy, _oz = self._traj3d_xform.origin_ned
        # NED z is down, so height above the origin is -z.
        alt = max(self._traj3d_min_alt, min(self._traj3d_max_alt, -z))
        z = -alt
        r = math.hypot(x - ox, y - oy)
        if r > self._traj3d_max_horiz and r > 1e-6:
            s = self._traj3d_max_horiz / r
            x = ox + (x - ox) * s
            y = oy + (y - oy) * s
        return (x, y, z)

    def _traj3d_send(self, pos, vel, yaw=None):
        """Send one SET_POSITION_TARGET_LOCAL_NED setpoint.

        Position-only by default; position+velocity when feed-forward is enabled
        and available; position+absolute-yaw when ``yaw`` is given (forward-only
        mode). X/Y/Z stay CLEAR in every mask (do-not-regress rule).
        """
        # Per-axis velocity clamp on the setpoint delta: a safety net against
        # jumps from replans / resets / clamping (plan section 4.5). Disabled
        # in waypoint mode: the leg target is a single distant point and
        # ArduPilot's position controller limits its own approach speed.
        if (self._traj3d_last_setpoint is not None
                and self._traj3d_max_vel > 0
                and self._traj_mode != 'waypoint'):
            dt = 1.0 / max(self._traj3d_rate, 1.0)
            lim = self._traj3d_max_vel * dt
            x, y, z = pos
            px, py, pz = self._traj3d_last_setpoint
            dx, dy, dz = x - px, y - py, z - pz
            d = max(abs(dx), abs(dy), abs(dz))
            if d > lim:
                s = lim / d
                pos = (px + dx * s, py + dy * s, pz + dz * s)
        self._traj3d_last_setpoint = pos

        x, y, z = pos
        if yaw is not None:
            mask = _TRAJ3D_POS_YAW_MASK
            yaw_cmd = float(yaw)
        else:
            yaw_cmd = 0.0
        if vel is not None and self._traj3d_use_ff:
            vx, vy, vz = vel
            # position + velocity (+ yaw if present): clear the velocity bits.
            mask = (mask
                    & ~mavutil.mavlink.POSITION_TARGET_TYPEMASK_VX_IGNORE
                    & ~mavutil.mavlink.POSITION_TARGET_TYPEMASK_VY_IGNORE
                    & ~mavutil.mavlink.POSITION_TARGET_TYPEMASK_VZ_IGNORE)
        else:
            vx = vy = vz = 0.0
        with self._lock:
            master = self._master
            if master is None:
                return False
            try:
                master.mav.set_position_target_local_ned_send(
                    0, 1, 1,
                    mavutil.mavlink.MAV_FRAME_LOCAL_NED,
                    mask,
                    x, y, z,
                    vx, vy, vz,
                    0.0, 0.0, 0.0,       # acceleration (ignored)
                    yaw_cmd, 0.0)        # yaw (used when yaw given), rate ignored
            except Exception as e:       # noqa: BLE001
                self.get_logger().warn('traj3d: setpoint send failed: %s' % e)
                return False
        return True